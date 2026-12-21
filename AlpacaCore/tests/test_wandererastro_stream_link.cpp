// AlpacaCore
// Copyright (c) 2025-2026 Joey Troy and contributors
//
// This file is part of AlpacaCore.
//
// AlpacaCore is licensed under the GNU Affero General Public License,
// version 3 or (at your option) any later version (AGPL-3.0-or-later),
// with an additional permission allowing combination with proprietary
// device-vendor SDKs. See the LICENSE file in this repository for the full
// license text and the vendor-SDK linking exception, or the license online at:
// https://www.gnu.org/licenses/agpl-3.0.html

// The link cases the WandererAstro cover, filter wheel and box share (issue #2690): serial ownership (#1202) and
// decision 0009 link loss (#1988, #2262). The three drivers read their frames through one
// wandererastro_stream_session, so each case body is written once and run over a traits struct that says how to
// build the driver, which frames the pty fake streams and what each device reads and refuses. Device-specific
// link cases (the hangup-mid-wait Connect, the frame parsers, the write paths) stay in each driver's own file.

#include <alpacacore/util/connection_resolver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/vendor/wandererastro/wandererastro_box_protocol_wrapper.h>
#include <alpacacore/vendor/wandererastro/wandererastro_box_switch_driver.h>
#include <alpacacore/vendor/wandererastro/wandererastro_covercalibrator_driver.h>
#include <alpacacore/vendor/wandererastro/wandererastro_filterwheel_driver.h>
#include <alpacacore/vendor/wandererastro/wandererastro_filterwheel_protocol_wrapper.h>
#include <alpacacore/vendor/wandererastro/wandererastro_protocol_wrapper.h>
#include <alpacacore/vendor/wandererastro/wandererastro_rotator_driver.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <typeinfo>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_pty_write.h"
#include "fake_serial_streamer.h"
#include "fake_task_clock.h"
#include "fake_usb_serial_tree.h"
#include "foreign_driver_stubs.h"
#include "wandererastro_serial_ownership_helpers.h"
#include "wandererastro_streamer_helpers.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::FakeSerialStreamer;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::require_alpaca_error;
using alpacacore::test::wait_until;
using alpacacore::test::wanderer::advance_one_pass;
using alpacacore::test::wanderer::drain_after_mute;
using std::chrono::milliseconds;

// Every trait names: the driver type, the frame the fake streams (kFrame), a frame from another unit of the same
// device (kReplugFrame, so a reconnect shows which unit answered), bytes that never parse (kGarbage), the model its
// frame names (kModel), a factory with and without an injected clock, one that auto-detects under test roots, and the
// device-specific reads the shared bodies call. For the auto-detect scan frame cases: the protocol wrapper and its
// config, a scan frame no stream sends (seed_frame(), read back as kSeedReading) and the reading kReplugFrame gives.

namespace wanderer = alpacacore::vendor::wandererastro;

struct CoverLink {
    using Driver = alpacacore::CoverCalibratorDriver;
    // <model>A<fw>A<closePos>A<openPos>A<curPos>A<voltage>A<brightness>A<dew>A<asiair>
    static constexpr const char* kFrame = "WandererCoverV4ProA20240301A10.0A270.0A10.0A12.5A0A0A0\n";
    static constexpr const char* kReplugFrame = "WandererCoverV4ProA20240301A10.0A270.0A270.0A12.5A0A0A0\n";
    static constexpr const char* kGarbage = "garbage\n";
    static constexpr const char* kModel = "WandererCoverV4Pro";

    static std::unique_ptr<Driver> make_auto(const alpacacore::catalog::AttachedDeviceRoots& roots) {
        return alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator_by_index(0, 0, roots);
    }
    static std::unique_ptr<Driver> make(const std::string& port) {
        return alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, port);
    }
    static std::unique_ptr<Driver> make(const std::string& port, FakeTaskClock& clock) {
        return alpacacore::vendor::wandererastro::create_wandererastro_covercalibrator(0, port, 19200, clock);
    }
    static std::size_t scan(const alpacacore::catalog::AttachedDeviceRoots& roots) {
        return wanderer::enumerate_wanderer_ports(roots).size();
    }
    using Wrapper = wanderer::WandererProtocolWrapper;
    using Config = wanderer::ConnectionConfig;
    static wanderer::WandererStatus seed_frame() {
        wanderer::WandererStatus s;
        s.valid = true;
        s.model = "WandererCoverV4Pro";
        s.firmware_version = 20240301;
        s.close_position = 10.0;
        s.open_position = 270.0;
        s.current_position = 99.0;
        s.voltage = 12.5;
        return s;
    }
    static constexpr double kSeedReading = 99.0;
    static constexpr double kReplugReading = 270.0;
    static double reading(const Wrapper& wrapper) { return wrapper.get_status().current_position; }
    // The first frame's reading, live from the stream.
    static void require_live(Driver& driver) { REQUIRE(driver.get_cover_state() == alpacacore::CoverState::Closed); }
    static void check_replugged(Driver& driver, const FakeSerialStreamer&) {
        CHECK(driver.get_cover_state() == alpacacore::CoverState::Open);
    }
    // A command the driver writes to the device.
    static void command(Driver& driver) { driver.open_cover(); }
    // Faulted, not lost: Connected stays true, CoverState reads Unknown and commands refuse with DriverException.
    static void require_faulted(Driver& driver) {
        CHECK(driver.get_cover_state() == alpacacore::CoverState::Unknown);
        require_alpaca_error([&]() { driver.open_cover(); }, AlpacaError::DriverException);
    }
    // Every operational member answers NotConnected over a lost link, before any cache or fault check; the name is
    // static and keeps answering, and DeviceState is the empty list.
    static void require_lost(Driver& driver) {
        CHECK_FALSE(driver.get_connected());
        require_alpaca_error([&]() { (void)driver.get_cover_state(); }, AlpacaError::NotConnected);
        require_alpaca_error([&]() { (void)driver.get_cover_moving(); }, AlpacaError::NotConnected);
        require_alpaca_error([&]() { (void)driver.get_calibrator_state(); }, AlpacaError::NotConnected);
        require_alpaca_error([&]() { (void)driver.get_brightness(); }, AlpacaError::NotConnected);
        require_alpaca_error([&]() { (void)driver.get_max_brightness(); }, AlpacaError::NotConnected);
        require_alpaca_error([&]() { driver.open_cover(); }, AlpacaError::NotConnected);
        require_alpaca_error([&]() { driver.halt_cover(); }, AlpacaError::NotConnected);
        require_alpaca_error([&]() { driver.calibrator_on(10); }, AlpacaError::NotConnected);
        CHECK(driver.get_name() == "WandererAstro WandererCover V4");
        CHECK(driver.get_device_state().empty());
    }
};

struct WheelLink {
    using Driver = alpacacore::FilterWheelDriver;
    // <model>A<fw>A<position>A<letters>A<8 per-filter fields>A<deviceID>A
    static constexpr const char* kFrame = "WSFW368A20260124A3ABCDEFGHIA0A0A0A0A0A0A0A0A1A\n";
    static constexpr const char* kReplugFrame = "WSFW368A20260124A5ABCDEFGHIA0A0A0A0A0A0A0A0A1A\n";
    static constexpr const char* kGarbage = "ZZZZZZ\r";
    static constexpr const char* kModel = "WSFW368";

    static std::unique_ptr<Driver> make_auto(const alpacacore::catalog::AttachedDeviceRoots& roots) {
        return alpacacore::vendor::wandererastro::create_wandererastro_filterwheel_by_index(0, 0, roots);
    }
    static std::unique_ptr<Driver> make(const std::string& port) {
        return alpacacore::vendor::wandererastro::create_wandererastro_filterwheel(0, port);
    }
    static std::unique_ptr<Driver> make(const std::string& port, FakeTaskClock& clock) {
        return alpacacore::vendor::wandererastro::create_wandererastro_filterwheel(0, port, 19200, clock);
    }
    static std::size_t scan(const alpacacore::catalog::AttachedDeviceRoots& roots) {
        return wanderer::enumerate_wanderer_filterwheel_ports(roots).size();
    }
    using Wrapper = wanderer::WandererFilterWheelProtocolWrapper;
    using Config = wanderer::FilterWheelConnectionConfig;
    static wanderer::FilterWheelStatus seed_frame() {
        wanderer::FilterWheelStatus s;
        s.valid = true;
        s.model = "WSFW368";
        s.firmware_version = 20260124;
        s.position = 7;
        return s;
    }
    static constexpr double kSeedReading = 7.0;
    static constexpr double kReplugReading = 5.0;
    static double reading(const Wrapper& wrapper) { return wrapper.get_status().position; }
    static void require_live(Driver& driver) { REQUIRE(driver.get_position() == 2); }
    static void check_replugged(Driver& driver, const FakeSerialStreamer& replugged) {
        CHECK(driver.get_position() == 4);  // the replugged wheel's slot 5, not the old cache
        // The Connect homed the replugged wheel, as every Connect does.
        REQUIRE(replugged.wait_for_quiet(std::chrono::seconds(5)));
        CHECK(replugged.received("1500002"));
    }
    static void command(Driver& driver) { driver.set_position(5); }
    // Faulted, not lost: Connected stays true and Position refuses with DriverException.
    static void require_faulted(Driver& driver) {
        require_alpaca_error([&]() { (void)driver.get_position(); }, AlpacaError::DriverException);
    }
    // Position and moves answer NotConnected over a lost link, before the fault check or the cache; names and
    // offsets are driver-side and keep answering, and DeviceState is the empty list.
    static void require_lost(Driver& driver) {
        CHECK_FALSE(driver.get_connected());
        require_alpaca_error([&]() { (void)driver.get_position(); }, AlpacaError::NotConnected);
        require_alpaca_error([&]() { driver.set_position(5); }, AlpacaError::NotConnected);
        CHECK(driver.get_names().size() == 8);
        CHECK(driver.get_focus_offsets().size() == 8);
        CHECK(driver.get_device_state().empty());
    }
};

struct BoxLink {
    using Driver = alpacacore::SwitchDriver;
    // 22 'A'-terminated fields after the identity token; field 14 is the input voltage (13.1 V here, 12.4 V in the
    // replug frame).
    static constexpr const char* kFrame =
        "ZXWBProV3A20250410A-127.00A-127.00A-127.00A45.20A21.30A1.50A0.20A0.30A13.10A1A1A1A1A1A1A0A0A0A1A1A120A\n";
    static constexpr const char* kReplugFrame =
        "ZXWBProV3A20250410A-127.00A-127.00A-127.00A45.20A21.30A1.50A0.20A0.30A12.40A1A1A1A1A1A1A0A0A0A1A1A120A\n";
    static constexpr const char* kGarbage = "garbageA";
    static constexpr const char* kModel = "ZXWBProV3";

    static std::unique_ptr<Driver> make_auto(const alpacacore::catalog::AttachedDeviceRoots& roots) {
        return alpacacore::vendor::wandererastro::create_wandererastro_box_switch_by_index(0, 0, roots);
    }
    static std::unique_ptr<Driver> make(const std::string& port) {
        return alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, port);
    }
    static std::unique_ptr<Driver> make(const std::string& port, FakeTaskClock& clock) {
        return alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, port, 19200, clock);
    }
    static std::size_t scan(const alpacacore::catalog::AttachedDeviceRoots& roots) {
        return wanderer::enumerate_wandererbox_ports(roots).size();
    }
    using Wrapper = wanderer::WandererBoxProtocolWrapper;
    using Config = wanderer::BoxConnectionConfig;
    static wanderer::BoxState seed_frame() {
        wanderer::BoxState s;
        s.valid = true;
        s.model = "ZXWBProV3";
        s.firmware_version = 20250410;
        s.input_voltage = 99.0;
        return s;
    }
    static constexpr double kSeedReading = 99.0;
    static constexpr double kReplugReading = 12.4;
    static double reading(const Wrapper& wrapper) { return wrapper.get_state().input_voltage; }
    static void require_live(Driver& driver) { REQUIRE(driver.get_switch_value(14) == 13.1); }
    static void check_replugged(Driver& driver, const FakeSerialStreamer&) {
        CHECK(driver.get_switch_value(14) == 12.4);  // the replugged box's frame, not the old cache
    }
    static void command(Driver& driver) { driver.set_switch(7, false); }
    // Faulted, not lost: Connected stays true and reads refuse with DriverException.
    static void require_faulted(Driver& driver) {
        require_alpaca_error([&]() { (void)driver.get_switch_value(14); }, AlpacaError::DriverException);
    }
    // Every operational member answers NotConnected over a lost link, before any cache or fault check; MaxSwitch is
    // static and keeps answering, and DeviceState is the empty list.
    static void require_lost(Driver& driver) {
        CHECK_FALSE(driver.get_connected());
        require_alpaca_error([&]() { (void)driver.get_switch_value(14); }, AlpacaError::NotConnected);
        require_alpaca_error([&]() { (void)driver.get_switch(7); }, AlpacaError::NotConnected);
        require_alpaca_error([&]() { driver.set_switch(7, true); }, AlpacaError::NotConnected);
        require_alpaca_error([&]() { driver.set_switch_value(10, 128.0); }, AlpacaError::NotConnected);
        require_alpaca_error([&]() { (void)driver.get_can_write(7); }, AlpacaError::NotConnected);
        CHECK(driver.get_max_switch() == 24);
        CHECK(driver.get_device_state().empty());
    }
};

// One frame of each WandererAstro product other than `model`, with no line terminator: a moving wheel may send none.
std::vector<std::pair<std::string, std::string>> other_products(const std::string& model) {
    std::vector<std::pair<std::string, std::string>> others;
    for (const std::string frame :
         {CoverLink::kFrame, WheelLink::kFrame, BoxLink::kFrame, "WandererRotatorMiniA20250101A0A0A0A\n"}) {
        const std::string other = frame.substr(0, frame.find('A'));
        if (other != model) others.emplace_back(other, frame.substr(0, frame.size() - 1));
    }
    return others;
}

}  // namespace

// ---------------------------------------------------------------------------
// Issue #3605: every product is a CH340 adapter, so after a replug a remembered port can be another product's.
// ---------------------------------------------------------------------------

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_stream_session.cpp handshake not throwing for
// other_product_, so the other product reads as silence.
TEMPLATE_TEST_CASE("WandererAstro stream link - a Connect that hears another product names a stale port (issue #3605)",
                   "[wandererastro][serial][issue3605]", CoverLink, WheelLink, BoxLink) {
    for (const auto& [model, frame] : other_products(TestType::kModel)) {
        CAPTURE(model);
        FakeSerialStreamer other(frame, milliseconds(50));
        auto driver = TestType::make(other.slave_path());
        std::string message;
        try {
            driver->set_connected(true);
        } catch (const alpacacore::util::StaleEndpoint& error) {
            CHECK(error.error_code() == AlpacaError::NotConnected);
            message = error.what();
        } catch (const alpacacore::AlpacaException& error) {
            FAIL_CHECK("not a StaleEndpoint: " << error.what());
        }
        CHECK(message.find("device reported '" + model + "'") != std::string::npos);
        CHECK_FALSE(driver->get_connected());
        CHECK_FALSE(alpacacore::util::is_serial_port_in_use(other.slave_path()));
    }
}

// A rescan opens every CH340 on the host, so only another product's complete model token may start one.
// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_stream_session.cpp note_product accepting a token
// that a line ending cut short, or one no WandererAstro product sends.
TEMPLATE_TEST_CASE("WandererAstro stream link - silence and unknown bytes do not name a stale port (issue #3605)",
                   "[wandererastro][serial][issue3605]", CoverLink, WheelLink, BoxLink) {
    const auto cut_short = other_products(TestType::kModel).front().first + "\n";
    for (const std::string& frame :
         {std::string(), std::string(TestType::kGarbage), std::string("OtherDeviceA20240301A1A\n"), cut_short}) {
        CAPTURE(frame);
        FakeSerialStreamer fake(frame, milliseconds(50));
        fake.set_muted(frame.empty());
        auto driver = TestType::make(fake.slave_path());
        bool stale = false;
        int code = 0;
        try {
            driver->set_connected(true);
        } catch (const alpacacore::AlpacaException& error) {
            stale = dynamic_cast<const alpacacore::util::StaleEndpoint*>(&error) != nullptr;
            code = error.error_code();
        }
        CHECK(code == AlpacaError::NotConnected);
        CHECK_FALSE(stale);
    }
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_stream_session.cpp handshake throwing a plain
// AlpacaException for another product, so connect_resolved never scans again.
TEMPLATE_TEST_CASE("WandererAstro stream link - a reconnect finds its device after a USB port swap (issue #3605)",
                   "[wandererastro][serial][autodetect][replug][issue3605]", CoverLink, WheelLink, BoxLink) {
    alpacacore::test::FakeUsbSerialTree tree;
    FakeSerialStreamer first(TestType::kFrame, milliseconds(50));
    tree.add_linked_port("ttyUSB0", first.slave_path(), "1a86", "", "USB Serial");
    auto driver = TestType::make_auto(tree.roots());
    driver->set_connected(true);
    REQUIRE(alpacacore::util::is_serial_port_in_use(first.slave_path()));
    driver->set_connected(false);

    // The swap: the remembered node now streams another product, and the device answers on the other node.
    first.set_frame(other_products(TestType::kModel).front().second);
    REQUIRE(alpacacore::test::wanderer::wait_for_frames(first, 2));
    FakeSerialStreamer second(TestType::kFrame, milliseconds(50));
    tree.add_linked_port("ttyUSB1", second.slave_path(), "1a86", "", "USB Serial");

    CHECK_NOTHROW(driver->set_connected(true));
    CHECK(driver->get_connected());
    CHECK(alpacacore::util::is_serial_port_in_use(second.slave_path()));
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(first.slave_path()));
    driver->set_connected(false);
}

// ---------------------------------------------------------------------------
// Serial ownership (issue #1202): the link claims its port, releases it, and puts back line settings another
// program changed.
// ---------------------------------------------------------------------------

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_stream_session.cpp connect skipping the
// SerialPortClaim acquire, so a port another device holds is opened.
TEMPLATE_TEST_CASE("WandererAstro stream link - refuses a port another device holds (issue #1202)",
                   "[wandererastro][serial][issue1202]", CoverLink, WheelLink, BoxLink) {
    namespace util = alpacacore::util;
    FakeSerialStreamer fake(TestType::kFrame, milliseconds(300));
    const speed_t before = alpacacore::test::wanderer::line_speed(fake.keepalive_fd());
    auto claim = util::SerialPortClaim::acquire(fake.slave_path(), util::SerialClaimKind::Link, "Other device");
    REQUIRE(claim);

    auto driver = TestType::make(fake.slave_path());
    const std::string error = alpacacore::test::wanderer::connect_error([&] { driver->set_connected(true); });
    CHECK(error.find("Other device") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
    // Refused before the open: the holder's line settings are untouched.
    CHECK(alpacacore::test::wanderer::line_speed(fake.keepalive_fd()) == before);
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_stream_session.cpp disconnect not releasing the
// serial claim, so the port stays in use after the Disconnect.
TEMPLATE_TEST_CASE("WandererAstro stream link - holds its port while connected and releases it (issue #1202)",
                   "[wandererastro][serial][issue1202]", CoverLink, WheelLink, BoxLink) {
    FakeSerialStreamer fake(TestType::kFrame, milliseconds(300));
    auto driver = TestType::make(fake.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
    driver->set_connected(false);
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(fake.slave_path()));
    // TIOCEXCL and the claim are both gone: the same port connects again.
    driver->set_connected(true);
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_stream_session.cpp the reader pacing its read on
// VTIME instead of keeping VMIN=1 reads stoppable, so a Disconnect on a retuned silent link never returns.
TEMPLATE_TEST_CASE("WandererAstro stream link - Disconnect returns after the port is retuned to VMIN=1 (issue #1202)",
                   "[wandererastro][serial][issue1202]", CoverLink, WheelLink, BoxLink) {
    FakeSerialStreamer fake(TestType::kFrame, milliseconds(300));
    auto driver = TestType::make(fake.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // A silent link under a blocking-read retune: a VTIME-paced reader would
    // park in read() and never see its stop flag.
    fake.set_muted(true);
    REQUIRE(fake.wait_for_quiet(std::chrono::seconds(5)));
    alpacacore::test::wanderer::retune_to_blocking_read(fake.keepalive_fd());
    std::this_thread::sleep_for(milliseconds(1200));

    CHECK(alpacacore::test::wanderer::returns_within([&] { driver->set_connected(false); }, std::chrono::seconds(3),
                                                     [&] { fake.set_muted(false); }));
    CHECK_FALSE(driver->get_connected());
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_stream_session.cpp the link-fault path not
// restoring the line settings (the saved speed) before it ends the link.
TEMPLATE_TEST_CASE("WandererAstro stream link - link fault restores retuned line settings (issue #1202)",
                   "[wandererastro][serial][issue1202]", CoverLink, WheelLink, BoxLink) {
    FakeTaskClock clock;  // outlives the driver
    FakeSerialStreamer fake(TestType::kFrame, milliseconds(50));
    auto driver = TestType::make(fake.slave_path(), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(alpacacore::test::wanderer::line_speed(fake.keepalive_fd()) == B19200);

    // Bytes keep arriving but no frame parses (the wrong baud's garbage), so no
    // read ever times out and tty_read()'s own restore never runs.
    fake.set_frame(TestType::kGarbage);
    REQUIRE(alpacacore::test::wanderer::wait_for_frames(fake, 1));
    alpacacore::test::wanderer::set_line_speed(fake.keepalive_fd(), B9600);
    std::this_thread::sleep_for(milliseconds(700));
    REQUIRE(alpacacore::test::wanderer::line_speed(fake.keepalive_fd()) == B9600);

    REQUIRE(advance_one_pass(clock, milliseconds(10001)));
    CHECK(wait_until([&] { return !driver->get_link_fault().empty(); }, milliseconds(2000)));
    CHECK(wait_until([&] { return alpacacore::test::wanderer::line_speed(fake.keepalive_fd()) == B19200; },
                     milliseconds(2000)));
    driver->set_connected(false);
}

// ---------------------------------------------------------------------------
// Decision 0009 (issues #1988, #2262): a hangup or EBADF is a lost link at once, a silence fault standing for
// util::kLinkStalenessBound is one too, the loss reason is the one fault text until the next Connect or
// Disconnect, and only the client relinks.
// ---------------------------------------------------------------------------

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_stream_session.cpp read_pass treating a hangup
// errno as a plain read error for the silence latch (no end of the link).
TEMPLATE_TEST_CASE("WandererAstro stream link - a cable pulled with the stream running loses the link at once (#1988)",
                   "[wandererastro][unit][fake][link-lost]", CoverLink, WheelLink, BoxLink) {
    FakeTaskClock clock;  // never advanced: only the hangup can end the link
    FakeSerialStreamer fake(TestType::kFrame, milliseconds(300));
    auto driver = TestType::make(fake.slave_path(), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    TestType::require_live(*driver);
    const std::string port = fake.slave_path();  // emptied by the cut

    fake.sever_link();
    // Real time: the reader meets the hangup on its next read.
    CHECK(wait_until([&] { return !driver->get_connected(); }, milliseconds(2000)));
    TestType::require_lost(*driver);
    CHECK(driver->get_link_fault().find("Serial link lost") != std::string::npos);
    CHECK_FALSE(driver->get_device_firmware().has_value());  // the cached firmware date went with the link
    CHECK(wait_until([&] { return !alpacacore::util::is_serial_port_in_use(port); }, milliseconds(2000)));
    CHECK_NOTHROW(driver->set_connected(false));
    CHECK_FALSE(driver->get_connected());
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_stream_session.cpp write returning a failed
// write as a DriverException instead of ending the link, so the command is not NotConnected.
TEMPLATE_TEST_CASE("WandererAstro stream link - a command on a pulled cable fails NotConnected (#1988)",
                   "[wandererastro][unit][fake][link-lost]", CoverLink, WheelLink, BoxLink) {
    FakeTaskClock clock;  // never advanced
    FakeSerialStreamer fake(TestType::kFrame, milliseconds(300));
    auto driver = TestType::make(fake.slave_path(), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    fake.sever_link();
    // The write meets the dead port, or the reader already has: either way
    // the command is NotConnected, never DriverException.
    require_alpaca_error([&]() { TestType::command(*driver); }, AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(driver->get_link_fault().empty());
    CHECK_NOTHROW(driver->set_connected(false));
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_stream_session.cpp check_link_silence never
// asking health_.fault_stale(now), so the fault stands with Connected true.
TEMPLATE_TEST_CASE("WandererAstro stream link - a silence fault standing 30 s loses the link (#1988)",
                   "[wandererastro][unit][fake][link-lost]", CoverLink, WheelLink, BoxLink) {
    FakeTaskClock clock;  // outlives the driver
    FakeSerialStreamer fake(TestType::kFrame, milliseconds(300));
    auto driver = TestType::make(fake.slave_path(), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const std::string port = fake.slave_path();

    fake.set_muted(true);
    REQUIRE(drain_after_mute(fake, clock));
    REQUIRE(advance_one_pass(clock, milliseconds(10001)));
    CHECK(driver->get_connected());
    TestType::require_faulted(*driver);
    REQUIRE(advance_one_pass(clock, alpacacore::util::kLinkStalenessBound - milliseconds(1)));
    CHECK(driver->get_connected());
    TestType::require_faulted(*driver);
    CHECK(alpacacore::util::is_serial_port_in_use(port));

    // The fault has now stood for the bound: the link is lost.
    REQUIRE(advance_one_pass(clock, milliseconds(1)));
    CHECK(wait_until([&] { return !driver->get_connected(); }, milliseconds(2000)));
    TestType::require_lost(*driver);
    CHECK(driver->get_link_fault().find("no status frame") != std::string::npos);
    CHECK(wait_until([&] { return !alpacacore::util::is_serial_port_in_use(port); }, milliseconds(2000)));
    CHECK_NOTHROW(driver->set_connected(false));
    CHECK(driver->get_link_fault().empty());
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_stream_session.cpp disconnect not clearing
// loss_reason_, so the reason outlives the Disconnect.
TEMPLATE_TEST_CASE("WandererAstro stream link - the loss reason stays until the next Disconnect or Connect (#1988)",
                   "[wandererastro][unit][fake][link-lost]", CoverLink, WheelLink, BoxLink) {
    FakeTaskClock clock;  // outlives the driver
    FakeSerialStreamer fake(TestType::kFrame, milliseconds(300));
    FakeSerialStreamer replugged(TestType::kReplugFrame, milliseconds(300));
    alpacacore::test::ReplugPort port(fake);
    auto driver = TestType::make(port.path.string(), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_link_fault().empty());

    fake.sever_link();
    REQUIRE(wait_until([&] { return !driver->get_connected(); }, milliseconds(2000)));
    const std::string reason = driver->get_link_fault();
    CHECK(reason.find("Serial link lost") != std::string::npos);
    clock.advance(std::chrono::minutes(5));  // nothing ages the kept reason away
    CHECK(driver->get_link_fault() == reason);

    driver->set_connected(false);
    CHECK(driver->get_link_fault().empty());

    port.replug(replugged);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
}

// Falsified by: each driver's set_connected keeping the idempotency check `connected == connected_.load()` (cover:
// wandererastro_covercalibrator_driver.cpp, wheel: wandererastro_filterwheel_driver.cpp, box:
// wandererastro_box_switch_driver.cpp), so a Connect over a lost link returns as already connected.
TEMPLATE_TEST_CASE("WandererAstro stream link - a Connect over a lost link reopens without a Disconnect (#1988)",
                   "[wandererastro][unit][fake][link-lost]", CoverLink, WheelLink, BoxLink) {
    FakeTaskClock clock;  // outlives the driver
    FakeSerialStreamer fake(TestType::kFrame, milliseconds(300));
    FakeSerialStreamer replugged(TestType::kReplugFrame, milliseconds(300));
    alpacacore::test::ReplugPort port(fake);
    auto driver = TestType::make(port.path.string(), clock);
    driver->set_connected(true);
    TestType::require_live(*driver);

    fake.sever_link();
    REQUIRE(wait_until([&] { return !driver->get_connected(); }, milliseconds(2000)));

    // No Disconnect: a Connect while the raw flag is still set must not be taken as already connected.
    port.replug(replugged);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    TestType::check_replugged(*driver, replugged);
    CHECK(driver->get_link_fault().empty());

    // A Disconnect over a lost link completes and clears the reason.
    const std::string replugged_port = replugged.slave_path();
    replugged.sever_link();
    REQUIRE(wait_until([&] { return !driver->get_connected(); }, milliseconds(2000)));
    CHECK_FALSE(driver->get_link_fault().empty());
    CHECK_NOTHROW(driver->set_connected(false));
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(replugged_port));
}

// Issue #2262: EBADF on the device's own fd is a lost link, as on every serial vendor (the shared util::SerialLink
// verdict). Before #2262 the wrapper said "EBADF is not one": its reader counted the read as a silent one and
// Connected kept reading true until the silence fault, then the staleness bound, caught up.
// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_stream_session.cpp read_pass counting an EBADF
// read as a silent one instead of a lost link.
TEMPLATE_TEST_CASE("WandererAstro stream link - EBADF on the device's fd loses the link at once",
                   "[wandererastro][unit][fake][link-lost][issue2262]", CoverLink, WheelLink, BoxLink) {
    FakeTaskClock clock;  // never advanced: only the EBADF can end the link
    FakeSerialStreamer fake(TestType::kFrame, milliseconds(300));
    const std::string port = fake.slave_path();
    const auto before = alpacacore::test::fds_open_on(port);
    auto driver = TestType::make(port, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(port));
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::make_fd_unusable(fd));  // the reader's read and a command's write both meet EBADF

    CHECK(wait_until([&] { return !driver->get_connected(); }, milliseconds(2000)));
    CHECK(driver->get_link_fault() == "Serial link lost (errno 9)");
    CHECK(wait_until([&] { return !alpacacore::util::is_serial_port_in_use(port); }, milliseconds(2000)));
    CHECK_NOTHROW(driver->set_connected(false));
    CHECK(driver->get_link_fault().empty());  // decision 0009 rule 5: a Disconnect clears the reason
}

// ---------------------------------------------------------------------------
// The auto-detect scan's frame seeds the Connect (issue #3482): the scan has just read a whole frame from the port,
// so the Connect that reopens it does not wait for a second one. The WandererBox streams a frame every 3.2 s, and
// waiting twice took an auto-detect Connect past ConformU's 5 s limit on hardware.
// ---------------------------------------------------------------------------

// A tty left in another program's settings: the probe sets the line itself before it listens.
// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_box_protocol_wrapper.cpp:68 (and the same line of
// the cover's wandererastro_protocol_wrapper.cpp:58 and the wheel's wandererastro_filterwheel_protocol_wrapper.cpp:64)
// removing util::make_raw_8n1(tty, B19200) from configure_line.
TEMPLATE_TEST_CASE("WandererAstro stream link - the auto-detect probe sets 19200 raw before it listens",
                   "[wandererastro][serial][autodetect]", CoverLink, WheelLink, BoxLink) {
    alpacacore::test::FakeUsbSerialTree tree;
    FakeSerialStreamer streamer(TestType::kFrame, milliseconds(20));
    tree.add_linked_port("ttyUSB0", streamer.slave_path(), "1a86", "", "USB Serial");
    struct termios tty {};
    REQUIRE(tcgetattr(streamer.keepalive_fd(), &tty) == 0);
    tty.c_lflag |= ICANON | ECHO;
    cfsetispeed(&tty, B9600);
    cfsetospeed(&tty, B9600);
    REQUIRE(tcsetattr(streamer.keepalive_fd(), TCSANOW, &tty) == 0);

    REQUIRE(TestType::scan(tree.roots()) == 1);

    REQUIRE(tcgetattr(streamer.keepalive_fd(), &tty) == 0);
    CHECK(cfgetospeed(&tty) == B19200);
    CHECK((tty.c_lflag & (ICANON | ECHO)) == 0);
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_serial_scan.h select_port() not copying the scan's
// frame into config.scan_frame, so the Connect waits for a frame the muted stream never sends.
TEMPLATE_TEST_CASE("WandererAstro stream link - an auto-detect Connect lands the scan's frame without a second wait",
                   "[wandererastro][serial][autodetect]", CoverLink, WheelLink, BoxLink) {
    alpacacore::test::FakeUsbSerialTree tree;
    FakeSerialStreamer streamer(TestType::kFrame, milliseconds(20));
    tree.add_linked_port("ttyUSB0", streamer.slave_path(), "1a86", "", "USB Serial");

    // The stream stops once the scan has read its frame and closed the port (the driver logs "Auto-detected" after
    // the scan, before it reopens the port), and the reopen's flush drops anything queued: the Connect reads nothing.
    std::atomic<bool> muted{false};
    std::atomic<bool> quiet{false};
    const alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Info, [&](alpacacore::logging::LogLevel, std::string_view message) {
            if (muted.load() || message.find("Auto-detected ") == std::string_view::npos) {
                return;
            }
            streamer.set_muted(true);
            quiet.store(streamer.wait_for_quiet(std::chrono::seconds(5)));
            muted.store(true);
        });

    auto driver = TestType::make_auto(tree.roots());
    driver->set_connected(true);
    REQUIRE(muted.load());
    REQUIRE(quiet.load());
    REQUIRE(driver->get_connected());
    TestType::require_live(*driver);
    driver->set_connected(false);
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_stream_session.cpp handshake() not landing its
// seed before the read loop, so the Connect of a port that sends nothing times out.
TEMPLATE_TEST_CASE("WandererAstro stream link - a fresh scan frame stands for the Connect's first frame",
                   "[wandererastro][serial][autodetect]", CoverLink, WheelLink, BoxLink) {
    // Holds its first frame for a minute: anything the Connect reads, it read from the seed.
    FakeSerialStreamer silent(TestType::kFrame, milliseconds(300), std::chrono::seconds(60));
    typename TestType::Wrapper wrapper;
    typename TestType::Config config;
    config.serial_port = silent.slave_path();
    config.scan_frame = TestType::seed_frame();
    config.scan_frame_at = std::chrono::steady_clock::now();
    CHECK(wrapper.connect(config) == TestType::seed_frame().model);
    CHECK(TestType::reading(wrapper) == TestType::kSeedReading);
    wrapper.disconnect();
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_stream_session.h scan_frame_is_fresh() ignoring
// kScanFrameMaxAge, so a scan frame from long ago is served as the device's state.
TEMPLATE_TEST_CASE("WandererAstro stream link - a stale scan frame is dropped for the Connect's own frame",
                   "[wandererastro][serial][autodetect]", CoverLink, WheelLink, BoxLink) {
    // The port sends nothing, and the Connect allows no time of its own (the box keeps its 3.5 s frame window): a
    // dropped seed leaves nothing to land, so the Connect fails instead of serving the old frame.
    FakeSerialStreamer silent(TestType::kFrame, milliseconds(300), std::chrono::seconds(60));
    typename TestType::Wrapper wrapper;
    typename TestType::Config config;
    config.serial_port = silent.slave_path();
    config.serial_timeout_s = 0;
    config.scan_frame = TestType::seed_frame();
    config.scan_frame_at = std::chrono::steady_clock::now() - std::chrono::seconds(10);  // past the 3.5 s bound
    require_alpaca_error([&]() { wrapper.connect(config); }, AlpacaError::NotConnected);
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_stream_session.h scan_seed() checking the frame's
// age when the seed is built rather than when it lands, so a frame that aged past the bound while the open waited
// behind another scan's probe is still served.
TEST_CASE("WandererAstro stream link - a scan frame that ages while the open waits for a probe is dropped",
          "[wandererastro][serial][autodetect]") {
    FakeSerialStreamer silent(CoverLink::kFrame, milliseconds(300), std::chrono::seconds(60));
    CoverLink::Wrapper wrapper;
    CoverLink::Config config;
    config.serial_port = silent.slave_path();
    config.serial_timeout_s = 0;
    config.scan_frame = CoverLink::seed_frame();
    // Another scan's probe holds the port; the Connect's open waits for it (a probe is waited for, a link refused).
    auto probe = alpacacore::util::SerialPortClaim::acquire(silent.slave_path(),
                                                            alpacacore::util::SerialClaimKind::Probe, "Another scan");
    REQUIRE(probe);
    config.scan_frame_at = std::chrono::steady_clock::now();  // fresh when the Connect starts
    std::jthread releaser([&probe] {  // joined before the checks, and on a failed check's unwind
        std::this_thread::sleep_for(std::chrono::milliseconds(3700));  // past kScanFrameMaxAge
        probe.release();
    });
    std::string refused;
    const int code = alpacacore::test::error_code_of([&]() { wrapper.connect(config); }, &refused);
    releaser.join();
    CHECK(code == AlpacaError::NotConnected);
    CHECK(refused.find("No WandererCover status detected") != std::string::npos);
}

// Decision 0009 rule 5: after a loss, a Disconnect that meets a held reconnect is recorded against it and still tears
// down, because the raw connected_ stays true over a lost link; the reconnect then finds it at entry and stays down.
// Falsified by: each driver's set_connected passing `false` instead of `connected_.load()` to
// record_disconnect_if_connect_in_flight, so the recorded Disconnect returns before the teardown.
TEMPLATE_TEST_CASE("WandererAstro stream link - a Disconnect recorded against a reconnect ends the kept fault",
                   "[wandererastro][unit][fake][link-lost]", CoverLink, WheelLink, BoxLink) {
    FakeTaskClock clock;  // outlives the driver
    FakeSerialStreamer fake(TestType::kFrame, milliseconds(300));
    alpacacore::test::Latch held;  // before the driver: its task blocks on it
    auto driver = TestType::make(fake.slave_path(), clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    fake.sever_link();
    REQUIRE(wait_until([&] { return !driver->get_connected(); }, milliseconds(2000)));
    REQUIRE_FALSE(driver->get_link_fault().empty());

    alpacacore::vendor::wandererastro::set_connection_spawn_for_testing(*driver, [&held](std::function<void()> body) {
        return std::thread([&held, body = std::move(body)] {
            held.block();
            body();
        });
    });
    driver->connect();
    REQUIRE(held.wait_entered());  // the connect task runs through the hook
    REQUIRE(driver->get_connecting());
    driver->set_connected(false);
    CHECK(driver->get_link_fault().empty());
    held.release();
    REQUIRE(wait_until([&] { return !driver->get_connecting(); }, milliseconds(5000)));
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
}

// Each driver's connection spawn seam documents std::bad_cast for a driver its factories did not build (Mull run
// 50470332417).
// Falsified by: wandererastro_covercalibrator_driver.cpp:533, wandererastro_filterwheel_driver.cpp:407,
// wandererastro_box_switch_driver.cpp:559 and wandererastro_rotator_driver.cpp:405 set_connection_spawn_for_testing()
// dropping the reference cast's bad_cast throw, so it calls set_connection_spawn() through a null driver.
TEST_CASE("WandererAstro - each connection spawn seam refuses another driver", "[wandererastro][unit]") {
    namespace wanderer = alpacacore::vendor::wandererastro;
    const auto never = [](std::function<void()>) -> std::thread { return {}; };
    alpacacore::test::ForeignCoverCalibrator cover;
    alpacacore::test::ForeignFilterWheel wheel;
    alpacacore::test::ForeignSwitch box;
    alpacacore::test::ForeignRotator rotator;
    CHECK_THROWS_AS(wanderer::set_connection_spawn_for_testing(cover, never), std::bad_cast);
    CHECK_THROWS_AS(wanderer::set_connection_spawn_for_testing(wheel, never), std::bad_cast);
    CHECK_THROWS_AS(wanderer::set_connection_spawn_for_testing(box, never), std::bad_cast);
    CHECK_THROWS_AS(wanderer::set_connection_spawn_for_testing(rotator, never), std::bad_cast);
}
