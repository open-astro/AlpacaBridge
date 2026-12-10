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

#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/wandererastro/wandererastro_box_protocol_wrapper.h>
#include <alpacacore/vendor/wandererastro/wandererastro_box_switch_driver.h>
#include <alpacacore/version.h>
#include <poll.h>
#include <sys/ioctl.h>

#include <atomic>
#include <condition_variable>
#include <functional>
#include <mutex>

#include "catch2_compat.h"
#include "driver_rig.h"

namespace {

using alpacacore::test::require_alpaca_error;

}  // namespace

TEST_CASE("WandererAstro Box Switch Driver - Defaults", "[wandererastro][switch][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, "/dev/null");

    REQUIRE(driver != nullptr);
    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::Switch);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE_FALSE(driver->get_connected());
    CHECK(driver->get_name() == "WandererAstro WandererBox Pro V3");
    CHECK(driver->get_max_switch() == 24);
    CHECK_FALSE(driver->get_connecting());
}

TEST_CASE("WandererAstro Box Switch Driver - Device metadata", "[wandererastro][switch][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_box_switch(3, "/dev/null");

    REQUIRE(driver != nullptr);

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "WandererAstro WandererBox Pro V3 Power Box Switch Driver");
    CHECK(driver->get_driver_info() == "AlpacaCore WandererAstro WandererBox Switch Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 3);
    CHECK(driver->get_unique_id() == "WANDERERASTRO_BOX_3");
    // Firmware surfaces via the web UI only, and only once connected.
    CHECK_FALSE(driver->get_device_firmware().has_value());
}

TEST_CASE("WandererAstro Box Switch Driver - Not connected throws", "[wandererastro][switch][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, "/dev/null");

    REQUIRE_FALSE(driver->get_connected());
    require_alpaca_error([&]() { driver->get_switch(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_switch_value(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_switch(2, false); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_switch_value(4, 128.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_async(2, false); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_async_value(4, 0.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_state_change_complete(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_can_write(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_can_async(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_switch_name(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_switch_name(0, "x"); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_switch_description(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_min_switch_value(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_max_switch_value(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_switch_step(0); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("WandererAstro Box Switch Driver - Unsupported actions", "[wandererastro][switch][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, "/dev/null");

    CHECK(driver->get_supported_actions().empty());
    CHECK_FALSE(driver->can_action("anything"));

    require_alpaca_error([&]() { (void)driver->action("test", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("test", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { (void)driver->command_bool("test", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { (void)driver->command_string("test", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("WandererAstro Box Switch Driver - Value range validation", "[wandererastro][switch][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, "/dev/null");

    // ID validation must run before the connection check: an out-of-range ID
    // throws InvalidValue even while disconnected (ASCOM spec), not NotConnected.
    REQUIRE_FALSE(driver->get_connected());
    require_alpaca_error([&]() { driver->get_switch(-1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_switch(24); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_switch(24, true); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_switch(-1, false); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_switch_value(24); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_switch_value(24, 0.5); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_async_value(-1, 0.5); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_state_change_complete(24); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_switch_name(24); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_min_switch_value(-1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_max_switch_value(24); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_switch_step(24); }, alpacacore::AlpacaError::InvalidValue);
    // Position value validation itself runs after the connection check, so a
    // bad value on a disconnected driver reports NotConnected — same ordering
    // as the other Wanderer switch drivers.
    require_alpaca_error([&]() { driver->set_switch_value(4, 500.0); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("WandererAstro Box Switch Driver - Disconnected DeviceState", "[wandererastro][switch][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, "/dev/null");

    // DeviceState is the empty list while disconnected: the SwitchDriver base
    // builds it from the public getters, which throw NotConnected and are
    // omitted, and TimeStamp itself is withheld too (ASCOM read-all FAQ).
    const auto state = driver->get_device_state();
    REQUIRE(state.empty());
}

TEST_CASE("WandererAstro Box Switch Driver - Connect failure on invalid port", "[wandererastro][switch][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, "/dev/nonexistent-box-port");

    // Synchronous connect against a missing port must fail with NotConnected
    // and leave the driver disconnected.
    require_alpaca_error([&]() { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    // set_connected(false) while already disconnected is an idempotent no-op.
    std::atomic<bool> logged_disconnect{false};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message == "WandererBox disconnected") logged_disconnect.store(true);
                                       });
    CHECK_NOTHROW(driver->set_connected(false));
    CHECK_FALSE(logged_disconnect.load());
}

TEST_CASE("WandererAstro Box Protocol Wrapper - Defaults and disconnected state", "[wandererastro][switch][unit]") {
    using namespace alpacacore::vendor::wandererastro;

    // Hardware constants the Switch surface is built on.
    static_assert(kBoxPwmMax == 255);
    CHECK(kBoxDc34VoltageMin == 5.0);
    CHECK(kBoxDc34VoltageMax == 13.2);
    CHECK(kBoxDc34VoltageStep == 0.1);
    CHECK(kBoxCalibratedPowerMinFirmware == 20240216);

    WandererBoxProtocolWrapper wrapper;
    CHECK_FALSE(wrapper.is_connected());
    CHECK_FALSE(wrapper.get_firmware_date().has_value());

    const auto state = wrapper.get_state();
    CHECK_FALSE(state.valid);
    CHECK(state.input_voltage == 0.0);
    CHECK_FALSE(state.dc3_4);

    // Operations on a disconnected wrapper report NotConnected; out-of-range
    // arguments report InvalidValue regardless of connection.
    require_alpaca_error([&]() { wrapper.set_dc3_4(true); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { wrapper.set_pwm(5, 128); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { wrapper.set_pwm(5, 0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { wrapper.set_pwm(4, 128); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { wrapper.set_pwm(5, 256); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { wrapper.set_dc3_4_voltage(4.9); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { wrapper.set_dc3_4_voltage(5.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { wrapper.set_dc3_4_voltage(13.2); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { wrapper.set_dc3_4_voltage(13.3); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { wrapper.set_usb(5, true); }, alpacacore::AlpacaError::InvalidValue);

    // The protocol baud is fixed: a non-19200 config is rejected as
    // InvalidValue before any port is opened.
    BoxConnectionConfig bad_baud;
    bad_baud.serial_port = "/dev/null";
    bad_baud.baud_rate = 9600;
    require_alpaca_error([&]() { wrapper.connect(bad_baud); }, alpacacore::AlpacaError::InvalidValue);

    // Disconnect on a never-connected wrapper is a safe no-op.
    CHECK_NOTHROW(wrapper.disconnect());
}

// ---------------------------------------------------------------------------
// Issue #237: a device that stops streaming must not be served from the cache
// forever. Wire-level over a pty-backed streamer (fake_serial_streamer.h).
// ---------------------------------------------------------------------------

#include <chrono>
#include <future>
#include <thread>

#include "fake_serial_streamer.h"
#include "fake_task_clock.h"
#include "wandererastro_streamer_helpers.h"

namespace {

using alpacacore::test::wanderer::advance_one_pass;
using alpacacore::test::wanderer::drain_after_mute;

template <typename Pred>
bool wait_until_box(Pred pred, std::chrono::milliseconds limit) {
    const auto deadline = std::chrono::steady_clock::now() + limit;
    while (std::chrono::steady_clock::now() < deadline) {
        if (pred()) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return pred();
}

}  // namespace

// 22 'A'-terminated fields after the identity token, in the wire order the
// wrapper indexes: fw, probe1-3, humidity, ambient, total A, 19 V A, DC3-4 A,
// input V, USB3.1 x3, USB2 x2, DC3-4, DC5/6/7 PWM, DC8-9, DC10-11, DC3-4 set x10.
const char* const kBoxFrame =
    "ZXWBProV3A20250410A-127.00A-127.00A-127.00A45.20A21.30A1.50A0.20A0.30A13.10A1A1A1A1A1A1A0A0A0A1A1A120A\n";

TEST_CASE("WandererAstro Box Switch Driver - Silent link faults reads, frames restore them (issue #237)",
          "[wandererastro][switch][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(500));
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, box.slave_path(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_switch_value(14) == 13.1);  // input voltage, live from the stream
    driver->set_switch(7, true);                  // DC8-9: a commanded value that must not survive the fault
    CHECK(driver->get_switch(7));

    box.set_muted(true);
    auto value_read_throws = [&] {
        try {
            (void)driver->get_switch_value(14);
            return false;
        } catch (const alpacacore::AlpacaException&) {
            return true;
        }
    };
    REQUIRE(drain_after_mute(box, clock));
    // Reads keep answering from cache through exactly 10 s of silence (the
    // limit is inclusive); one millisecond more latches the fault.
    REQUIRE(advance_one_pass(clock, std::chrono::seconds(10)));
    CHECK(driver->get_switch_value(14) == 13.1);
    REQUIRE(advance_one_pass(clock, std::chrono::milliseconds(1)));
    const auto sent_before = box.commands().size();
    CHECK(value_read_throws());
    CHECK(driver->get_connected());                 // the client decides whether to reconnect
    CHECK(driver->get_link_fault() == "no status frame for 10 s");
    require_alpaca_error([&]() { (void)driver->get_switch_value(14); }, alpacacore::AlpacaError::DriverException);
    require_alpaca_error([&]() { (void)driver->get_switch(7); }, alpacacore::AlpacaError::DriverException);
    require_alpaca_error([&]() { driver->set_switch(7, false); }, alpacacore::AlpacaError::DriverException);
    require_alpaca_error([&]() { driver->set_switch_value(10, 128.0); }, alpacacore::AlpacaError::DriverException);
    // Nothing went on the wire while faulted.
    REQUIRE(box.wait_for_quiet(std::chrono::seconds(5)));  // the streamer has read whatever was written
    CHECK_FALSE(box.received("200"));
    CHECK(box.commands().size() == sent_before);
    // Static metadata does not depend on the box and keeps answering.
    CHECK(driver->get_can_write(7));
    CHECK_FALSE(driver->get_switch_name(14).empty());
    // DeviceState omits the unavailable members rather than failing outright.
    const auto state = driver->get_device_state();
    CHECK(state.empty());

    // The next frame restores the link without a reconnect.
    box.set_muted(false);
    CHECK(wait_until_box([&] { return !value_read_throws(); }, std::chrono::milliseconds(3000)));
    CHECK(driver->get_switch_value(14) == 13.1);
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    // A dead fd is no longer silence: see "a cable pulled with the stream
    // running loses the link at once" (decision 0009, issue #1988).
    CHECK_NOTHROW(driver->set_connected(false));
    CHECK_FALSE(driver->get_connected());
}

// Falsified by: wandererastro_stream_session.cpp handshake() retries a hangup to the deadline
TEST_CASE("WandererAstro Box Switch Driver - Connect fails at once when the port hangs up mid-wait",
          "[wandererastro][switch][unit][fake]") {
    // No frame for 60 s; the master closes 300 ms in. The handshake's budget is
    // at least 3.5 s, so a connect that returns well before it saw the hangup.
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(300), std::chrono::seconds(60));
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, box.slave_path(), 19200);
    std::thread severer([&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        box.sever_link();
    });
    const auto started = std::chrono::steady_clock::now();
    require_alpaca_error([&]() { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    const auto elapsed = std::chrono::steady_clock::now() - started;
    severer.join();
    CHECK(elapsed < std::chrono::milliseconds(2500));
    CHECK_FALSE(driver->get_connected());
}

// #508 item 1: a saved serial entry with an empty portPath is registered so it stays listed; its
// connect refuses in words the operator can act on instead of opening "" or auto-detecting.
TEST_CASE("WandererAstro Box Switch Driver - Connect with empty serial port names portPath",
          "[wandererastro][switch][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, "");
    std::string message;
    try {
        driver->set_connected(true);
    } catch (const alpacacore::AlpacaException& e) {
        message = e.what();
        CHECK(e.error_code() == alpacacore::AlpacaError::NotConnected);
    }
    CHECK(message.find("portPath") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
}

// ---------------------------------------------------------------------------
// Issue #1202: the box opens its port through util::SerialLink, so a port
// another device holds is refused untouched, its own claim is released on
// disconnect, a retuned port cannot hang Disconnect, and a link-fault latch
// puts back line settings another program changed.
// ---------------------------------------------------------------------------

#include <alpacacore/util/serial_port_registry.h>

#include "wandererastro_serial_ownership_helpers.h"

TEST_CASE("WandererAstro Box Switch Driver - Refuses a port another device holds (issue #1202)",
          "[wandererastro][switch][serial][issue1202]") {
    namespace util = alpacacore::util;
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(300));
    const speed_t before = alpacacore::test::wanderer::line_speed(box.keepalive_fd());
    auto claim = util::SerialPortClaim::acquire(box.slave_path(), util::SerialClaimKind::Link, "Other device");
    REQUIRE(claim);

    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, box.slave_path());
    const std::string error = alpacacore::test::wanderer::connect_error([&] { driver->set_connected(true); });
    CHECK(error.find("Other device") != std::string::npos);
    CHECK_FALSE(driver->get_connected());
    // Refused before the open: the holder's line settings are untouched.
    CHECK(alpacacore::test::wanderer::line_speed(box.keepalive_fd()) == before);
}

TEST_CASE("WandererAstro Box Switch Driver - Holds its port while connected and releases it (issue #1202)",
          "[wandererastro][switch][serial][issue1202]") {
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(300));
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, box.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(alpacacore::util::is_serial_port_in_use(box.slave_path()));
    driver->set_connected(false);
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(box.slave_path()));
    // TIOCEXCL and the claim are both gone: the same port connects again.
    driver->set_connected(true);
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

TEST_CASE("WandererAstro Box Switch Driver - Disconnect returns after the port is retuned to VMIN=1 (issue #1202)",
          "[wandererastro][switch][serial][issue1202]") {
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(300));
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, box.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // A silent link under a blocking-read retune: a VTIME-paced reader would
    // park in read() and never see its stop flag.
    box.set_muted(true);
    REQUIRE(box.wait_for_quiet(std::chrono::seconds(5)));
    alpacacore::test::wanderer::retune_to_blocking_read(box.keepalive_fd());
    std::this_thread::sleep_for(std::chrono::milliseconds(1200));

    CHECK(alpacacore::test::wanderer::returns_within([&] { driver->set_connected(false); }, std::chrono::seconds(3),
                                                     [&] { box.set_muted(false); }));
    CHECK_FALSE(driver->get_connected());
}

TEST_CASE("WandererAstro Box Switch Driver - Link fault restores retuned line settings (issue #1202)",
          "[wandererastro][switch][serial][issue1202]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(50));
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, box.slave_path(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(alpacacore::test::wanderer::line_speed(box.keepalive_fd()) == B19200);

    // Bytes keep arriving but no frame parses (the wrong baud's garbage), so no
    // read ever times out and tty_read()'s own restore never runs.
    box.set_frame("garbageA");
    REQUIRE(alpacacore::test::wanderer::wait_for_frames(box, 1));
    alpacacore::test::wanderer::set_line_speed(box.keepalive_fd(), B9600);
    std::this_thread::sleep_for(std::chrono::milliseconds(700));
    REQUIRE(alpacacore::test::wanderer::line_speed(box.keepalive_fd()) == B9600);

    REQUIRE(advance_one_pass(clock, std::chrono::milliseconds(10001)));
    CHECK(wait_until_box([&] { return !driver->get_link_fault().empty(); }, std::chrono::milliseconds(2000)));
    CHECK(wait_until_box([&] { return alpacacore::test::wanderer::line_speed(box.keepalive_fd()) == B19200; },
                         std::chrono::milliseconds(2000)));
    driver->set_connected(false);
}

// Falsified by: wandererastro_box_switch_driver.cpp set_async/set_async_value return instead of throwing
//   MethodNotImplemented, or get_state_change_complete returns false.
TEST_CASE("WandererAstro Box Switch Driver - Connected async pair and out-of-range ids",
          "[wandererastro][switch][unit][fake]") {
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(300));
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, box.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // Id 7 (DC8-9) is writable, id 0 (DC1) is read-only.
    for (const int id : {7, 0}) {
        CHECK(driver->get_state_change_complete(id));
        require_alpaca_error([&]() { driver->set_async(id, true); }, alpacacore::AlpacaError::NotImplemented);
        require_alpaca_error([&]() { driver->set_async_value(id, 1.0); }, alpacacore::AlpacaError::NotImplemented);
    }
    for (const int id : {-1, 24}) {
        require_alpaca_error([&]() { driver->set_async(id, true); }, alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { driver->set_async_value(id, 1.0); }, alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { (void)driver->get_state_change_complete(id); },
                             alpacacore::AlpacaError::InvalidValue);
    }
    driver->set_connected(false);
}

// Falsified by: wandererastro_box_switch_driver.cpp set_switch_name writes switch_names_[0] whatever the id,
//   or get_switch_description returns the name instead of the table description.
TEST_CASE("WandererAstro Box Switch Driver - Connected names and descriptions", "[wandererastro][switch][unit][fake]") {
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(300));
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, box.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    for (const int id : {7, 14}) {  // DC8-9 writable, Input Voltage read-only
        CHECK_FALSE(driver->get_switch_description(id).empty());
        driver->set_switch_name(id, "Renamed");
        CHECK(driver->get_switch_name(id) == "Renamed");
        CHECK(driver->get_switch_name(0) == "DC1");
        CHECK(driver->get_switch_description(id) != "Renamed");
    }
    CHECK(driver->get_switch_description(7) != driver->get_switch_description(14));

    for (const int id : {-1, 24}) {
        require_alpaca_error([&]() { (void)driver->get_switch_description(id); },
                             alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { driver->set_switch_name(id, "x"); }, alpacacore::AlpacaError::InvalidValue);
    }
    driver->set_connected(false);
}

// Falsified by: wandererastro_box_switch_driver.cpp:329 (read-only throw in set_switch_value) replaced with return,
//   or :276 get_can_write returning true, or a range member returning the wrong table row.
TEST_CASE("WandererAstro Box Switch Driver - Connected capability and range members on writable and read-only ids",
          "[wandererastro][switch][unit][fake]") {
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(300));
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, box.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    CHECK(driver->get_can_write(7));
    CHECK_FALSE(driver->get_can_async(7));
    CHECK(driver->get_min_switch_value(7) == 0.0);
    CHECK(driver->get_max_switch_value(7) == 1.0);
    CHECK(driver->get_switch_step(7) == 1.0);

    for (const int id : {0, 14}) {  // DC1 and Input Voltage are read-only
        CHECK_FALSE(driver->get_can_write(id));
        CHECK_FALSE(driver->get_can_async(id));
        const double before = driver->get_switch_value(id);
        const bool before_on = driver->get_switch(id);
        require_alpaca_error([&]() { driver->set_switch(id, true); }, alpacacore::AlpacaError::NotImplemented);
        require_alpaca_error([&]() { driver->set_switch_value(id, 1.0); }, alpacacore::AlpacaError::NotImplemented);
        CHECK(driver->get_switch_value(id) == before);
        CHECK(driver->get_switch(id) == before_on);
    }
    CHECK(driver->get_min_switch_value(0) == 0.0);
    CHECK(driver->get_max_switch_value(0) == 1.0);
    CHECK(driver->get_switch_step(0) == 1.0);
    CHECK(driver->get_max_switch_value(14) == 30.0);
    CHECK(driver->get_switch_step(14) == 0.01);

    for (const int id : {-1, 24}) {
        require_alpaca_error([&]() { (void)driver->get_can_write(id); }, alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { (void)driver->get_can_async(id); }, alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { (void)driver->get_min_switch_value(id); }, alpacacore::AlpacaError::InvalidValue);
    }
    driver->set_connected(false);
}

// #2204: Falsified by: wandererastro_box_protocol_wrapper.cpp frame_parser() matching only kBoxProV3ModelToken.
TEST_CASE("WandererAstro Box Switch Driver - another Pro version connects under a generic name (#2204)",
          "[wandererastro][switch][unit][fake]") {
    const bool unlisted = GENERATE(false, true);
    CAPTURE(unlisted);
    std::string frame = kBoxFrame;
    if (unlisted) frame.replace(0, std::string_view("ZXWBProV3").size(), "ZXWBProV4");
    alpacacore::test::FakeSerialStreamer box(frame, std::chrono::milliseconds(50));
    std::atomic<unsigned> unlisted_warnings{0};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message.starts_with("Box reports an unlisted model "))
                                               unlisted_warnings.fetch_add(1);
                                       });
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, box.slave_path());
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(driver->get_name() == (unlisted ? "WandererAstro Switch" : "WandererAstro WandererBox Pro V3"));
    CHECK(unlisted_warnings.load() == (unlisted ? 1u : 0u));
    driver->set_connected(false);
}

// #2204: Falsified by: wandererastro_box_protocol_wrapper.cpp is_box_model_token() accepting any ZXWB token.
TEST_CASE("WandererAstro Box Switch Driver - another Box product is refused (#2204)",
          "[wandererastro][switch][unit][fake]") {
    alpacacore::test::FakeSerialStreamer box(
        "ZXWBPlusV3A20250410A-127.00A-127.00A-127.00A45.20A21.30A1.50A0.20A0.30A13.10A1A1A1A1A1A1A0A0A0A1A1A120A\n",
        std::chrono::milliseconds(50));
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, box.slave_path());
    CHECK_THROWS_AS(driver->set_connected(true), alpacacore::AlpacaException);
    CHECK_FALSE(driver->get_connected());
}

// ---------------------------------------------------------------------------
// Decision 0009 (issue #1988): a hangup is a lost link at once, a silence fault
// standing for util::kLinkStalenessBound is one too, the loss reason is the one
// fault text until the next Connect or Disconnect, and only the client relinks.
// ---------------------------------------------------------------------------

#include <alpacacore/util/link_health.h>

namespace {

// kBoxFrame with another input voltage (12.4 V), so a reconnect shows which box answered.
const char* const kReplugBoxFrame =
    "ZXWBProV3A20250410A-127.00A-127.00A-127.00A45.20A21.30A1.50A0.20A0.30A12.40A1A1A1A1A1A1A0A0A0A1A1A120A\n";

// Every operational member answers NotConnected over a lost link, before any
// cache or fault check; MaxSwitch is static and keeps answering, and
// DeviceState is the empty list.
void require_box_lost(alpacacore::SwitchDriver& driver) {
    CHECK_FALSE(driver.get_connected());
    require_alpaca_error([&]() { (void)driver.get_switch_value(14); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver.get_switch(7); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver.set_switch(7, true); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver.set_switch_value(10, 128.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver.get_can_write(7); }, alpacacore::AlpacaError::NotConnected);
    CHECK(driver.get_max_switch() == 24);
    CHECK(driver.get_device_state().empty());
}

}  // namespace

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_stream_session.cpp read_pass treating a
// hangup errno as a plain read error for the silence latch (no end of the link).
TEST_CASE("WandererAstro Box Switch Driver - a cable pulled with the stream running loses the link at once (#1988)",
          "[wandererastro][switch][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;  // never advanced: only the hangup can end the link
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(300));
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, box.slave_path(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(driver->get_switch_value(14) == 13.1);
    const std::string port = box.slave_path();  // emptied by the cut

    box.sever_link();
    // Real time: the reader meets the hangup on its next read.
    CHECK(wait_until_box([&] { return !driver->get_connected(); }, std::chrono::milliseconds(2000)));
    require_box_lost(*driver);
    CHECK(driver->get_link_fault().find("Serial link lost") != std::string::npos);
    CHECK(wait_until_box([&] { return !alpacacore::util::is_serial_port_in_use(port); },
                         std::chrono::milliseconds(2000)));
    CHECK_NOTHROW(driver->set_connected(false));
    CHECK_FALSE(driver->get_connected());
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_box_switch_driver.cpp get_connected returning
// connected_.load() alone.
TEST_CASE("WandererAstro Box Switch Driver - a command on a pulled cable fails NotConnected (#1988)",
          "[wandererastro][switch][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;  // never advanced
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(300));
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, box.slave_path(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    box.sever_link();
    // The write meets the dead port, or the reader already has: either way
    // the command is NotConnected, never DriverException.
    require_alpaca_error([&]() { driver->set_switch(7, false); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(driver->get_link_fault().empty());
    CHECK_NOTHROW(driver->set_connected(false));
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_stream_session.cpp check_link_silence never
// asking health_.fault_stale(now), so the fault stands with Connected true.
TEST_CASE("WandererAstro Box Switch Driver - a silence fault standing 30 s loses the link (#1988)",
          "[wandererastro][switch][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(300));
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, box.slave_path(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const std::string port = box.slave_path();

    box.set_muted(true);
    REQUIRE(drain_after_mute(box, clock));
    REQUIRE(advance_one_pass(clock, std::chrono::milliseconds(10001)));
    // Faulted, not lost: Connected stays true and reads refuse with DriverException.
    CHECK(driver->get_connected());
    require_alpaca_error([&]() { (void)driver->get_switch_value(14); }, alpacacore::AlpacaError::DriverException);
    REQUIRE(advance_one_pass(clock, alpacacore::util::kLinkStalenessBound - std::chrono::milliseconds(1)));
    CHECK(driver->get_connected());
    require_alpaca_error([&]() { (void)driver->get_switch_value(14); }, alpacacore::AlpacaError::DriverException);
    CHECK(alpacacore::util::is_serial_port_in_use(port));

    // The fault has now stood for the bound: the link is lost.
    REQUIRE(advance_one_pass(clock, std::chrono::milliseconds(1)));
    CHECK(wait_until_box([&] { return !driver->get_connected(); }, std::chrono::milliseconds(2000)));
    require_box_lost(*driver);
    CHECK(driver->get_link_fault().find("no status frame") != std::string::npos);
    CHECK(wait_until_box([&] { return !alpacacore::util::is_serial_port_in_use(port); },
                         std::chrono::milliseconds(2000)));
    CHECK_NOTHROW(driver->set_connected(false));
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_stream_session.cpp disconnect not clearing
// loss_reason_, so the reason outlives the Disconnect.
TEST_CASE("WandererAstro Box Switch Driver - the loss reason stays until the next Disconnect or Connect (#1988)",
          "[wandererastro][switch][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(300));
    alpacacore::test::FakeSerialStreamer replugged(kReplugBoxFrame, std::chrono::milliseconds(300));
    alpacacore::test::ReplugPort port(box);
    auto driver =
        alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, port.path.string(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_link_fault().empty());

    box.sever_link();
    REQUIRE(wait_until_box([&] { return !driver->get_connected(); }, std::chrono::milliseconds(2000)));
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

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_box_switch_driver.cpp set_connected keeping the
// idempotency check `connected == connected_.load()`, so a Connect over a lost link returns as already connected.
TEST_CASE("WandererAstro Box Switch Driver - a Connect over a lost link reopens without a Disconnect (#1988)",
          "[wandererastro][switch][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(300));
    alpacacore::test::FakeSerialStreamer replugged(kReplugBoxFrame, std::chrono::milliseconds(300));
    alpacacore::test::ReplugPort port(box);
    auto driver =
        alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, port.path.string(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_switch_value(14) == 13.1);

    box.sever_link();
    REQUIRE(wait_until_box([&] { return !driver->get_connected(); }, std::chrono::milliseconds(2000)));

    // No Disconnect: a Connect while the raw flag is still set must not be taken as already connected.
    port.replug(replugged);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_switch_value(14) == 12.4);  // the replugged box's frame, not the old cache
    CHECK(driver->get_link_fault().empty());

    // A Disconnect over a lost link completes and clears the reason.
    const std::string replugged_port = replugged.slave_path();
    replugged.sever_link();
    REQUIRE(wait_until_box([&] { return !driver->get_connected(); }, std::chrono::milliseconds(2000)));
    CHECK_FALSE(driver->get_link_fault().empty());
    CHECK_NOTHROW(driver->set_connected(false));
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(replugged_port));
}

namespace {
// Real time: what the case waits for is the reader thread meeting the dead fd.
template <typename Pred>
bool wait_for_2262(Pred pred, std::chrono::milliseconds limit) {
    const auto deadline = std::chrono::steady_clock::now() + limit;
    while (std::chrono::steady_clock::now() < deadline) {
        if (pred()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return pred();
}
}  // namespace

// Issue #2262: EBADF on the device's own fd is a lost link, as on every serial vendor (the shared util::SerialLink
// verdict). Before #2262 the wrapper said "EBADF is not one": its reader counted the read as a silent one and
// Connected kept reading true until the silence fault, then the staleness bound, caught up.
TEST_CASE("WandererAstro Box Switch Driver - EBADF on the device's fd loses the link at once",
          "[wandererastro][switch][unit][fake][link-lost][issue2262]") {
    alpacacore::test::FakeTaskClock clock;  // never advanced: only the EBADF can end the link
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(300));
    const std::string port = box.slave_path();
    const auto before = alpacacore::test::fds_open_on(port);
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, port, 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    const int fd = alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(port));
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::make_fd_unusable(fd));  // the reader's read and a command's write both meet EBADF

    CHECK(wait_for_2262([&] { return !driver->get_connected(); }, std::chrono::milliseconds(2000)));
    CHECK(driver->get_link_fault() == "Serial link lost (errno 9)");
    CHECK(
        wait_for_2262([&] { return !alpacacore::util::is_serial_port_in_use(port); }, std::chrono::milliseconds(2000)));
    CHECK_NOTHROW(driver->set_connected(false));
    CHECK(driver->get_link_fault().empty());  // decision 0009 rule 5: a Disconnect clears the reason
}

// ---------------------------------------------------------------------------
// FakeSerialStreamer WandererBox mode (#2905): the opt-in box_outputs argument makes each output command the box
// takes rewrite that output's frame field, so a switch write can be read back from the stream.
// ---------------------------------------------------------------------------

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <string>
#include <utility>
#include <vector>

namespace {

// A box-mode streamer: the frame follows the box's output commands.
alpacacore::test::FakeSerialStreamer box_mode_streamer(const char* frame) {
    return {frame, std::chrono::milliseconds(50), std::chrono::milliseconds(0), std::chrono::milliseconds(0), 0.0,
            true};
}

// Writes each command, '\n'-terminated, on @p streamer's slave as the driver would, and waits until the fake has
// recorded every one (a box-mode command is applied under the lock that records it).
bool send_box_commands(const alpacacore::test::FakeSerialStreamer& streamer, const std::vector<std::string>& commands) {
    const int fd = ::open(streamer.slave_path().c_str(), O_RDWR | O_NOCTTY);
    if (fd < 0) return false;
    termios tio{};
    bool ok = ::tcgetattr(fd, &tio) == 0;
    ::cfmakeraw(&tio);
    ok = ok && ::tcsetattr(fd, TCSANOW, &tio) == 0;
    for (const auto& command : commands) {
        const std::string line = command + "\n";
        ok = ok && ::write(fd, line.data(), line.size()) == static_cast<ssize_t>(line.size());
    }
    ::close(fd);
    return ok && alpacacore::test::wait_until(
                     [&] {
                         return std::all_of(commands.begin(), commands.end(),
                                            [&](const std::string& c) { return streamer.received(c); });
                     },
                     std::chrono::seconds(5));
}

}  // namespace

// Falsified by: fake_serial_streamer.h apply_box_command writing a three-digit command to field family + 1.
TEST_CASE("FakeSerialStreamer - box mode rewrites each output's frame field", "[wandererastro][switch][unit][fake]") {
    auto box = box_mode_streamer(kBoxFrame);
    REQUIRE(send_box_commands(
        box, {"110", "120", "130", "140", "150", "100", "5010", "6128", "7255", "200", "210", "20095"}));
    CHECK(
        box.frame() ==
        "ZXWBProV3A20250410A-127.00A-127.00A-127.00A45.20A21.30A1.50A0.20A0.30A13.10A0A0A0A0A0A0A10A128A255A0A0A95A\n");

    REQUIRE(send_box_commands(box, {"111", "121", "131", "141", "151", "101", "5000", "201", "211", "20132"}));
    CHECK(
        box.frame() ==
        "ZXWBProV3A20250410A-127.00A-127.00A-127.00A45.20A21.30A1.50A0.20A0.30A13.10A1A1A1A1A1A1A0A128A255A1A1A132A\n");
}

// Falsified by: fake_serial_streamer.h apply_box_command dropping the PWM value <= 255 check.
TEST_CASE("FakeSerialStreamer - box mode ignores a value the box refuses", "[wandererastro][switch][unit][fake]") {
    auto box = box_mode_streamer(kBoxFrame);
    // PWM above 255, setpoints under 5.0 and over 13.2 V, a switch state of 2, unknown families and channels,
    // a non-digit code; then one command the box takes, so every refused one has been read first.
    REQUIRE(send_box_commands(box, {"5256", "20049", "20133", "102", "160", "220", "4100", "8100", "11x", "6077"}));
    CHECK(box.frame() ==
          "ZXWBProV3A20250410A-127.00A-127.00A-127.00A45.20A21.30A1.50A0.20A0.30A13.10A1A1A1A1A1A1A0A77A0A1A1A120A\n");
}

// Falsified by: fake_serial_streamer.h FakeSerialStreamer constructor defaulting box_outputs to true.
TEST_CASE("FakeSerialStreamer - the fixed frame ignores a box command by default",
          "[wandererastro][switch][unit][fake]") {
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(50));
    REQUIRE(send_box_commands(box, {"110", "5128", "20095"}));
    CHECK(box.frame() == kBoxFrame);
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_box_protocol_wrapper.cpp set_usb sending
//   12 + group in place of 11 + group.
TEST_CASE("WandererAstro Box Switch Driver - each output write comes back in the next frame",
          "[wandererastro][switch][unit][fake]") {
    auto box = box_mode_streamer(kBoxFrame);
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, box.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // Every writable output (ids 2-13) to a value the fixed frame does not hold.
    const std::vector<std::pair<int, double>> writes{{2, 0.0}, {3, 9.5}, {4, 10.0}, {5, 128.0}, {6, 255.0}, {7, 0.0},
                                                     {8, 0.0}, {9, 0.0}, {10, 0.0}, {11, 0.0},  {12, 0.0},  {13, 0.0}};
    for (const auto& [id, value] : writes) {
        driver->set_switch_value(id, value);
    }
    REQUIRE(alpacacore::test::wait_until([&] { return box.received("150"); },
                                         std::chrono::seconds(5)));  // the last write's command, USB2.0 4-6 off

    // A reconnect drops the commanded values, so each read below is the box's streamed frame.
    driver->set_connected(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    for (const auto& [id, value] : writes) {
        INFO("switch " << id);
        CHECK(driver->get_switch_value(id) == value);
    }
    CHECK(driver->get_switch_value(14) == 13.1);  // a sensor no write touches
    driver->set_connected(false);
}

// Falsified by: wandererastro_box_switch_driver.cpp connect retaining commands from a closed link.
TEST_CASE("WandererAstro Box Switch Driver - reconnect drops the old commanded state",
          "[wandererastro][switch][unit][fake]") {
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(20));
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, box.slave_path());
    driver->set_connected(true);
    driver->set_switch_value(5, 128.0);
    CHECK(driver->get_switch_value(5) == 128.0);
    driver->set_switch(7, false);
    CHECK_FALSE(driver->get_switch(7));
    CHECK(driver->get_switch_value(7) == 0.0);

    driver->set_connected(false);
    driver->set_connected(true);
    CHECK(driver->get_switch_value(5) == 0.0);
    CHECK(driver->get_switch(7));
    driver->set_connected(false);
}

// ---------------------------------------------------------------------------
// Issue #2893: every line of the WandererBox wrapper and driver, through
// fakes: the auto-detect scan over a fake /dev and sysfs tree, the frame
// parser's resynchronisation, writes and reads that fail without losing the
// port, and the loss and connect races held at a test seam.
// ---------------------------------------------------------------------------

#include <alpacacore/util/serial_io.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/vendor/wandererastro/wandererastro_box_protocol_wrapper.h>
#include <fcntl.h>
#include <unistd.h>

#include <atomic>
#include <cmath>
#include <cstdint>
#include <set>

#include "deferred_connect_cases.h"

namespace {

namespace wanderer = alpacacore::vendor::wandererastro;
using alpacacore::test::alpaca_error_message;
using alpacacore::test::wait_until;

// kBoxFrame from another box: firmware 20250501, input 12.0 V.
const char* const kOtherBoxFrame =
    "ZXWBProV3A20250501A-127.00A-127.00A-127.00A45.20A21.30A1.50A0.20A0.30A12.00A1A1A1A1A1A1A0A0A0A1A1A120A\n";

wanderer::BoxConnectionConfig box_config(const std::string& port, int timeout_s = 3) {
    wanderer::BoxConnectionConfig config;
    config.serial_port = port;
    config.serial_timeout_s = timeout_s;
    return config;
}

int box_fd(const std::string& port, const std::set<int>& before) {
    return alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(port));
}

}  // namespace

// Falsified by: wandererastro_box_protocol_wrapper.cpp enumerate_wandererbox_ports() not adding a by-id port to
// `probed`, so its raw node is probed again and the box is listed twice.
TEST_CASE("WandererAstro Box scan - lists boxes by-id and by raw node and skips what it must not open",
          "[wandererastro][switch][autodetect]") {
    namespace util = alpacacore::util;
    alpacacore::test::FakeUsbSerialTree tree;
    const alpacacore::test::wanderer::ScopedScanRoots roots(wanderer::set_wandererbox_scan_roots_for_testing, tree);
    alpacacore::test::FakeSerialStreamer by_id(kBoxFrame, std::chrono::milliseconds(20));
    alpacacore::test::FakeSerialStreamer raw(kOtherBoxFrame, std::chrono::milliseconds(20));
    alpacacore::test::FakeSerialStreamer unnamed(kBoxFrame, std::chrono::milliseconds(20));
    alpacacore::test::FakeSerialStreamer ftdi(kBoxFrame, std::chrono::milliseconds(20));
    alpacacore::test::FakeSerialStreamer cover("WandererCoverV4ProA20240301A10.0A270.0A10.0A12.5A0A0A0\n",
                                               std::chrono::milliseconds(20));
    alpacacore::test::FakeSerialStreamer other_held(kBoxFrame, std::chrono::milliseconds(20));
    alpacacore::test::FakeSerialStreamer sibling(kBoxFrame, std::chrono::milliseconds(20));

    tree.add_linked_port("ttyUSB0", by_id.slave_path(), "1a86", "", "USB Serial", "usb-1a86_USB_Serial-if00-port0");
    const std::string not_a_tty = tree.add_port("ttyUSB2", "1a86", "", "USB Serial", "usb-1a86_CH340_file-if00");
    tree.add_by_id_link("usb-1a86_USB_Serial_gone-if00", (tree.dev() / "ttyUSB_gone").string());
    tree.add_by_id_link("usb-FTDI_FT232R_USB_UART-if00", unnamed.slave_path());
    // Both endpoints respond, but the raw fallback stops before ttyUSB10.
    tree.add_linked_port("ttyUSB1", raw.slave_path(), "1a86", "", "USB2.0-Serial");
    tree.add_linked_port("ttyUSB10", unnamed.slave_path(), "1a86", "", "USB Serial");
    tree.add_linked_port("ttyUSB3", ftdi.slave_path(), "0403", "FTDI", "FT232R USB UART");
    tree.add_linked_port("ttyUSB4", cover.slave_path(), "1a86", "", "USB Serial");
    tree.add_linked_port("ttyUSB5", other_held.slave_path(), "1a86", "", "USB Serial");
    tree.add_linked_port("ttyUSB6", sibling.slave_path(), "1a86", "", "USB Serial");
    auto claim = util::SerialPortClaim::acquire(other_held.slave_path(), util::SerialClaimKind::Link, "Other device");
    REQUIRE(claim);
    auto connected = wanderer::create_wandererastro_box_switch(1, sibling.slave_path());
    connected->set_connected(true);
    REQUIRE(connected->get_connected());

    std::atomic<bool> probed_dangling{false};
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Info, [&](alpacacore::logging::LogLevel, std::string_view message) {
            if (message.starts_with("Probing ") && message.find("USB_Serial_gone") != std::string_view::npos) {
                probed_dangling.store(true);
            }
        });
    const auto found = wanderer::enumerate_wandererbox_ports();
    CHECK_FALSE(probed_dangling.load());
    REQUIRE(found.size() == 3);
    CHECK(found[0].port_path == by_id.slave_path());
    CHECK(found[0].device_id == "usb-1a86_USB_Serial-if00-port0");
    CHECK(found[0].model == "ZXWBProV3");
    CHECK(found[0].firmware_version == 20250410);
    CHECK(found[1].port_path == raw.slave_path());
    CHECK(found[1].device_id.empty());
    CHECK(found[1].firmware_version == 20250501);
    CHECK(found[2].port_path == sibling.slave_path());
    CHECK(found[2].model.empty());
    CHECK_FALSE(util::is_serial_port_in_use(not_a_tty));
    CHECK(connected->get_connected());
    connected->set_connected(false);
}

// A port that goes silent is read to the probe's deadline: the first read_until() times out, so the probe gives up
// on every run. A decoy that keeps streaming only reaches the deadline by timing (the loop's own deadline check can
// win instead).
// Falsified by: wandererastro_box_protocol_wrapper.cpp await_frame() answering a state where its read times out (the
// non-Terminator break), so a port silent to the deadline is listed as a box.
TEST_CASE("WandererAstro Box scan - gives up on a port that is silent until the probe deadline",
          "[wandererastro][switch][autodetect]") {
    alpacacore::test::FakeUsbSerialTree tree;
    const alpacacore::test::wanderer::ScopedScanRoots roots(wanderer::set_wandererbox_scan_roots_for_testing, tree);
    alpacacore::test::FakeSerialStreamer quiet(kBoxFrame, std::chrono::milliseconds(20));
    quiet.set_muted(true);
    REQUIRE(quiet.wait_for_quiet(std::chrono::seconds(5)));  // no write in flight; the probe's flush drops the rest
    tree.add_linked_port("ttyUSB0", quiet.slave_path(), "1a86", "", "USB Serial");
    CHECK(wanderer::enumerate_wandererbox_ports().empty());
}

// Falsified by: wandererastro_box_switch_driver.cpp set_connected not assigning the auto-detected port to
// effective.serial_port, so the connect refuses an empty portPath.
TEST_CASE("WandererAstro Box Switch Driver - auto-detect picks the indexed box and names what it found",
          "[wandererastro][switch][autodetect]") {
    alpacacore::test::FakeUsbSerialTree tree;
    const alpacacore::test::wanderer::ScopedScanRoots roots(wanderer::set_wandererbox_scan_roots_for_testing, tree);
    auto none = wanderer::create_wandererastro_box_switch_by_index(0, 0);
    none->connect();
    REQUIRE(alpacacore::test::wait_connect_task_done(*none));
    CHECK(none->get_last_connect_error().find("No WandererBox Pro V3 found on any serial port.") != std::string::npos);
    CHECK_FALSE(none->get_connected());

    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(20));
    tree.add_linked_port("ttyUSB0", box.slave_path(), "1a86", "", "USB Serial");
    auto second = wanderer::create_wandererastro_box_switch_by_index(0, 1);
    CHECK(alpaca_error_message([&] { second->set_connected(true); }, alpacacore::AlpacaError::NotConnected) ==
          "Box index 1 out of range (detected 1)");
    auto first = wanderer::create_wandererastro_box_switch_by_index(0, 0);
    first->set_connected(true);
    CHECK(first->get_connected());
    CHECK(first->get_switch_value(14) == 13.1);
    first->set_connected(false);
}

// Repeats @p unit every 20 ms, but only once the probe has flushed its input (tcflush TCIOFLUSH): the pty master is
// in packet mode, which reports a flush on the slave as a status byte with TIOCPKT_FLUSHWRITE. Every byte the probe
// reads therefore comes from the start of a unit, whatever the scheduling.
class FlushGatedStream {
public:
    explicit FlushGatedStream(std::string unit) : unit_(std::move(unit)) {
        int on = 1;
        if (::ioctl(pty_.master_fd(), TIOCPKT, &on) != 0) throw std::runtime_error("FlushGatedStream: TIOCPKT failed");
        worker_ = std::thread([this] { run(); });
    }
    ~FlushGatedStream() {
        stop_.store(true);
        worker_.join();
    }
    FlushGatedStream(const FlushGatedStream&) = delete;
    FlushGatedStream& operator=(const FlushGatedStream&) = delete;
    std::string slave_path() const { return pty_.slave_path(); }

private:
    void run() {
        bool flushed = false;
        while (!stop_.load()) {
            struct pollfd pfd {};
            pfd.fd = pty_.master_fd();
            pfd.events = POLLIN;
            if (::poll(&pfd, 1, 20) > 0 && (pfd.revents & POLLIN) != 0) {
                unsigned char status[64];  // packet mode: byte 0 of each read is the status
                const ssize_t n = ::read(pty_.master_fd(), status, sizeof(status));
                if (n > 0 && (status[0] & TIOCPKT_FLUSHWRITE) != 0) flushed = true;
            }
            if (flushed) {
                alpacacore::test::pty_write_bounded(pty_.master_fd(), unit_, stop_);
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
        }
    }

    alpacacore::test::PtyPair pty_{"FlushGatedStream"};
    const std::string unit_;
    std::atomic<bool> stop_{false};
    std::thread worker_;
};

// The overlong run is the first thing the probe reads, so its read overflows on every run. A plain
// FakeSerialStreamer let the probe join the stream anywhere after its flush, and a join in the last 64 bytes of the
// run (or inside the frame) found the frame with no overflow. The 100 bytes only have to exceed the read's
// 65-byte token limit; the frame behind the run is then found after the overflow.
// Falsified by: wandererastro_box_protocol_wrapper.cpp:152 the Overflow branch's continue replaced by a break (the
// probe gives up on the run and finds no box).
TEST_CASE("WandererAstro Box Protocol Wrapper - Serial discovery overflows its read on a long run with no token end",
          "[wandererastro][switch][unit][fake][autodetect]") {
    alpacacore::test::FakeUsbSerialTree tree;
    const alpacacore::test::wanderer::ScopedScanRoots roots(wanderer::set_wandererbox_scan_roots_for_testing, tree);
    FlushGatedStream box(std::string(100, 'x') + "A" + kBoxFrame);
    tree.add_linked_port("ttyUSB0", box.slave_path(), "1a86", "", "USB Serial");

    const auto found = wanderer::enumerate_wandererbox_ports();
    REQUIRE(found.size() == 1);
    CHECK(found.front().port_path == box.slave_path());
    CHECK(found.front().firmware_version == 20250410);
}

// Falsified by: wandererastro_box_protocol_wrapper.cpp frame_parser() not dropping an overlong token (no
// token.clear()).
TEST_CASE("WandererAstro Box Protocol Wrapper - garbage and a malformed frame before a good one, at connect and after",
          "[wandererastro][switch][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    wanderer::WandererBoxProtocolWrapper wrapper(clock);
    // An overlong token, then a frame with a malformed field (its probe 1 reads "x"), then kBoxFrame.
    const std::string malformed =
        "ZXWBProV3A20250410AxA-127.00A-127.00A45.20A21.30A1.50A0.20A0.30A13.10A1A1A1A1A1A1A0A0A0A1A1A120A\n";
    alpacacore::test::FakeSerialStreamer box(std::string(80, 'B') + "A" + malformed + kBoxFrame,
                                             std::chrono::milliseconds(20));
    CHECK(wrapper.connect(box_config(box.slave_path())) == "ZXWBProV3");
    CHECK(wrapper.get_state().input_voltage == 13.1);

    // The connected reader skips the same garbage and keeps the last good frame until the next one.
    box.set_frame(std::string(80, 'B') + "A" + malformed);
    REQUIRE(alpacacore::test::wanderer::wait_for_frames(box, 3));
    CHECK(wrapper.get_state().input_voltage == 13.1);
    CHECK(wrapper.get_state().valid);
    std::string recovered = kBoxFrame;
    const auto volts = recovered.find("A13.10A");
    REQUIRE(volts != std::string::npos);
    recovered.replace(volts + 1, 5, std::string(65, 'x') + "12.5");
    box.set_frame(recovered);
    REQUIRE(wait_until([&] { return wrapper.get_state().input_voltage == 12.5; }, std::chrono::seconds(5)));
    box.set_frame(kOtherBoxFrame);
    CHECK(wait_until([&] { return wrapper.get_state().input_voltage == 12.0; }, std::chrono::seconds(5)));
    wrapper.disconnect();
}

// Falsified by: keeping the cached frame valid when check_link_silence latches a fault,
// or logging recovery on every received frame.
TEST_CASE("WandererAstro Box Protocol Wrapper - silence invalidates the cached frame until the stream resumes",
          "[wandererastro][switch][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(100));
    std::atomic<unsigned> frames{0};
    std::atomic<unsigned> recovery_messages{0};
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message.find("serial link restored") != std::string_view::npos) {
                                               recovery_messages.fetch_add(1);
                                           }
                                       });
    wanderer::WandererBoxProtocolWrapper wrapper(clock);
    wrapper.set_frame_hook_for_testing([&] { frames.fetch_add(1); });
    wrapper.connect(box_config(box.slave_path()));
    REQUIRE(wrapper.get_state().valid);
    REQUIRE(wait_until([&] { return frames.load() >= 3; }, std::chrono::seconds(2)));
    CHECK(recovery_messages.load() == 0);

    box.set_muted(true);
    REQUIRE(drain_after_mute(box, clock));
    REQUIRE(advance_one_pass(clock, std::chrono::milliseconds(10001)));
    CHECK(wrapper.link_alive());
    REQUIRE(wrapper.link_fault().has_value());
    CHECK_FALSE(wrapper.get_state().valid);

    const auto before_recovery = frames.load();
    box.set_muted(false);
    REQUIRE(alpacacore::test::wait_until([&] { return wrapper.get_state().valid; }, std::chrono::seconds(2)));
    CHECK_FALSE(wrapper.link_fault().has_value());
    REQUIRE(wait_until([&] { return frames.load() >= before_recovery + 3; }, std::chrono::seconds(2)));
    wrapper.disconnect();
    CHECK(recovery_messages.load() == 1);
}

TEST_CASE("WandererAstro Box Protocol Wrapper - Disconnect clears the latched silence fault",
          "[wandererastro][switch][unit][fake][link-lost]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, 20ms);
    wanderer::WandererBoxProtocolWrapper wrapper(clock);
    REQUIRE(wrapper.connect(box_config(box.slave_path())) == "ZXWBProV3");

    box.set_muted(true);
    REQUIRE(drain_after_mute(box, clock));
    REQUIRE(advance_one_pass(clock, 10001ms));
    REQUIRE(wrapper.link_fault() == "no status frame for 10 s");
    REQUIRE(wrapper.link_alive());

    wrapper.disconnect();
    CHECK_FALSE(wrapper.link_fault().has_value());
    CHECK_FALSE(wrapper.get_state().valid);
}

// Falsified by: the reader releasing the serial claim on an orderly stop before Disconnect clears the cache.
TEST_CASE("WandererAstro Box Protocol Wrapper - Disconnect owns the serial claim while resetting state",
          "[wandererastro][switch][unit][fake]") {
    using namespace std::chrono_literals;
    class ClaimObservingClock : public alpacacore::util::TaskClock {
    public:
        explicit ClaimObservingClock(std::string port) : port_(std::move(port)) {}

        clock::time_point now() const override {
            if (std::this_thread::get_id() == caller_) {
                caller_observed_claim = alpacacore::util::is_serial_port_in_use(port_);
            }
            return clock::time_point{};
        }

        bool wait_for(std::unique_lock<std::mutex>& lock, std::condition_variable& cv, std::chrono::nanoseconds timeout,
                      const std::function<bool()>& pred) override {
            return clock_.wait_for(lock, cv, timeout, pred);
        }

        void sleep_for(std::chrono::nanoseconds duration) override { clock_.sleep_for(duration); }

        mutable std::optional<bool> caller_observed_claim;

    private:
        const std::thread::id caller_ = std::this_thread::get_id();
        const std::string port_;
        alpacacore::test::FakeTaskClock clock_;
    };

    alpacacore::test::FakeSerialStreamer box(kBoxFrame, 20ms);
    const std::string port = box.slave_path();
    ClaimObservingClock clock(port);
    wanderer::WandererBoxProtocolWrapper wrapper(clock);
    REQUIRE(wrapper.connect(box_config(port)) == "ZXWBProV3");
    REQUIRE(alpacacore::util::is_serial_port_in_use(port));
    clock.caller_observed_claim.reset();
    wrapper.disconnect();
    CHECK(clock.caller_observed_claim == true);
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(port));
    CHECK_FALSE(wrapper.get_state().valid);
}

namespace {

// Invoke the callback once when the reader gets the test marker. Tests arm it
// after Connect, and retain the callback until the wrapper joins its reader.
using BoxMarkerCallback = std::function<ssize_t(int)>;
std::atomic<BoxMarkerCallback*> box_marker_callback{nullptr};

ssize_t box_read_marker(int fd, void* buffer, std::size_t size) {
    const auto bytes = ::read(fd, buffer, size);
    if (bytes == 1 && *static_cast<char*>(buffer) == 'x') {
        if (auto* callback = box_marker_callback.exchange(nullptr)) return (*callback)(fd);
    }
    return bytes;
}

class ScopedBoxMarkerRead {
public:
    explicit ScopedBoxMarkerRead(BoxMarkerCallback& callback)
        : previous_(alpacacore::util::tty_read_syscall_for_testing().exchange(box_read_marker)) {
        box_marker_callback.store(&callback);
    }

    ~ScopedBoxMarkerRead() {
        box_marker_callback.store(nullptr);
        alpacacore::util::tty_read_syscall_for_testing().store(previous_);
    }

    ScopedBoxMarkerRead(const ScopedBoxMarkerRead&) = delete;
    ScopedBoxMarkerRead& operator=(const ScopedBoxMarkerRead&) = delete;

private:
    alpacacore::util::TtyReadFn previous_;
};

}  // namespace

TEST_CASE("WandererAstro Box Protocol Wrapper - a quiet read window ignores stale errno",
          "[wandererastro][switch][unit][fake][link-lost]") {
    using namespace std::chrono_literals;
    std::atomic<bool> read_with_stale_errno{false};
    BoxMarkerCallback seed_errno = [&](int) {
        errno = EIO;
        read_with_stale_errno.store(true);
        return 1;
    };
    ScopedBoxMarkerRead marker(seed_errno);
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, 20ms);
    wanderer::WandererBoxProtocolWrapper wrapper(clock);
    REQUIRE(wrapper.connect(box_config(box.slave_path())) == "ZXWBProV3");

    box.set_frame("x");
    REQUIRE(wait_until([&] { return read_with_stale_errno.load(); }, 2s));
    box.set_muted(true);
    REQUIRE(drain_after_mute(box, clock));
    CHECK(wrapper.link_alive());
    CHECK_FALSE(wrapper.link_fault().has_value());
}

// Falsified by: treating every read error like a hangup and skipping the retry backoff.
TEST_CASE("WandererAstro Box Protocol Wrapper - non-loss read errors back off before retrying",
          "[wandererastro][switch][unit][fake][link-lost]") {
    using namespace std::chrono_literals;
    using SteadyClock = std::chrono::steady_clock;
    std::optional<SteadyClock::time_point> first_read;
    std::atomic<std::chrono::milliseconds::rep> retry_delay_ms{-1};
    BoxMarkerCallback inject_error = [&](int) {
        const auto now = SteadyClock::now();
        if (first_read) {
            retry_delay_ms.store(std::chrono::duration_cast<std::chrono::milliseconds>(now - *first_read).count());
        } else {
            first_read = now;
            box_marker_callback.store(&inject_error);
        }
        errno = EINVAL;
        return -1;
    };
    ScopedBoxMarkerRead marker(inject_error);
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, 20ms);
    wanderer::WandererBoxProtocolWrapper wrapper(clock);
    REQUIRE(wrapper.connect(box_config(box.slave_path())) == "ZXWBProV3");

    box.set_frame("xx");  // Queue both bytes together so only the reader's backoff delays its retry.
    REQUIRE(wait_until([&] { return retry_delay_ms.load() >= 0; }, 2s));
    CHECK(retry_delay_ms.load() >= 45);
    CHECK(wrapper.link_alive());
    CHECK_FALSE(wrapper.link_fault().has_value());
}

TEST_CASE("WandererAstro Box Protocol Wrapper - a stale fault does not replace a write's loss reason",
          "[wandererastro][switch][unit][fake][link-lost]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, 20ms);
    const std::string port = box.slave_path();
    std::atomic<int> write_code{0};
    BoxMarkerCallback lose_during_read;
    ScopedBoxMarkerRead marker(lose_during_read);
    wanderer::WandererBoxProtocolWrapper wrapper(clock);
    lose_during_read = [&](int fd) {
        alpacacore::test::replace_fd_on_tty(fd, port, O_RDONLY);
        write_code.store(alpacacore::test::worker_code_of([&] { wrapper.set_dc3_4(true); }));
        clock.advance(alpacacore::util::kLinkStalenessBound);
        return 1;
    };

    REQUIRE(wrapper.connect(box_config(port)) == "ZXWBProV3");
    box.set_muted(true);
    REQUIRE(drain_after_mute(box, clock));
    REQUIRE(advance_one_pass(clock, 10001ms));
    REQUIRE(wrapper.link_fault() == "no status frame for 10 s");
    REQUIRE(wrapper.link_alive());

    box.set_frame("xA");  // Force the read-side staleness check after the write loses the port.
    box.set_muted(false);
    REQUIRE(wait_until([&] { return !alpacacore::util::is_serial_port_in_use(port); }, 5s));
    CHECK(write_code.load() == alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(wrapper.link_alive());
    CHECK(wrapper.link_fault() == "Serial link lost (errno 9)");
}

TEST_CASE("WandererAstro Box Switch Driver - destruction joins a completed Connect and releases the port",
          "[wandererastro][switch][unit][fake]") {
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(20));
    const auto port = box.slave_path();
    {
        auto driver = wanderer::create_wandererastro_box_switch(0, port);
        driver->connect();
        REQUIRE(wait_until([&] { return !driver->get_connecting(); }, std::chrono::seconds(10)));
        REQUIRE(driver->get_connected());
        REQUIRE(alpacacore::util::is_serial_port_in_use(port));
        // The completed Connect still owns a joinable thread until the driver drains it.
    }
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(port));
}

// Falsified by: removing the destructor's disconnect, leaving the reader thread joinable.
TEST_CASE("WandererAstro Box Protocol Wrapper - destruction joins the reader and releases the port",
          "[wandererastro][switch][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(20));
    const auto port = box.slave_path();
    {
        wanderer::WandererBoxProtocolWrapper wrapper(clock);
        REQUIRE(wrapper.connect(box_config(port)) == "ZXWBProV3");
        REQUIRE(alpacacore::util::is_serial_port_in_use(port));
    }
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(port));
}

// Falsified by: frame_parser() accepting status fields before it has seen a model token,
// or staying in-frame after rejecting malformed fields.
TEST_CASE("WandererAstro Box Protocol Wrapper - headerless status never establishes a connection",
          "[wandererastro][switch][unit][fake]") {
    const std::string frame = kBoxFrame;
    const auto separator = frame.find('A');
    REQUIRE(separator != std::string::npos);
    const std::string fields = frame.substr(separator + 1);
    std::string stream = fields;
    SECTION("after a malformed frame") {
        const auto firmware_end = frame.find('A', separator + 1);
        REQUIRE(firmware_end != std::string::npos);
        stream = frame.substr(0, separator + 1) + "x" + frame.substr(firmware_end) + fields;
    }
    SECTION("before any identity token") {}

    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer box(stream, std::chrono::milliseconds(20));
    wanderer::WandererBoxProtocolWrapper wrapper(clock);
    require_alpaca_error([&] { wrapper.connect(box_config(box.slave_path(), 1)); },
                         alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(wrapper.is_connected());
    CHECK_FALSE(wrapper.get_state().valid);
}

// Falsified by: ignoring terminated tokens while treating overlong input as a terminal read.
// A stream that never goes quiet: each status token is terminated, none is an identity token, and the writer
// keeps the line full, so the reader never finds it empty. Connect must still end at its own deadline.
TEST_CASE("WandererAstro Box Protocol Wrapper - a headerless stream that never goes quiet ends Connect at its deadline",
          "[wandererastro][switch][unit][fake]") {
    using namespace std::chrono_literals;
    const std::string frame = kBoxFrame;
    const auto separator = frame.find('A');
    REQUIRE(separator != std::string::npos);
    std::string flood;
    while (flood.size() < 256 * 1024) flood += frame.substr(separator + 1);
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer box(flood, 0ms);
    wanderer::WandererBoxProtocolWrapper wrapper(clock);
    auto connect = std::async(std::launch::async, [&] {
        return alpacacore::test::worker_code_of([&] { wrapper.connect(box_config(box.slave_path(), 1)); });
    });
    const bool ended = connect.wait_for(20s) == std::future_status::ready;
    if (!ended) box.sever_link();  // unblock the hung connect so the case can fail instead of hanging
    CHECK(ended);
    CHECK(connect.get() == static_cast<int>(alpacacore::AlpacaError::NotConnected));
    CHECK_FALSE(wrapper.is_connected());
}

TEST_CASE("WandererAstro Box Protocol Wrapper - Connect skips an overlong token and reads the status frame",
          "[wandererastro][switch][unit][fake]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer box(std::string(65, 'x') + kBoxFrame, 20ms);
    wanderer::WandererBoxProtocolWrapper wrapper(clock);

    REQUIRE(wrapper.connect(box_config(box.slave_path(), 1)) == "ZXWBProV3");
    CHECK(wrapper.get_state().firmware_version == 20250410);
}

// Falsified by: scaling the configurable first-frame wait by division instead of multiplication.
TEST_CASE("WandererAstro Box Protocol Wrapper - Connect gives a delayed first frame the configured time",
          "[wandererastro][switch][unit][fake]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeTaskClock clock;
    // This frame arrives after the 3.5 s fixed allowance and before the full
    // 6.5 s deadline for a configured timeout of three seconds.
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, 20ms, 4500ms);
    wanderer::WandererBoxProtocolWrapper wrapper(clock);
    REQUIRE(wrapper.connect(box_config(box.slave_path(), 3)) == "ZXWBProV3");
    CHECK(wrapper.get_state().valid);
}

// Falsified by: starting the reader inside a frame or leaving it inside one after publication.
TEST_CASE("WandererAstro Box Protocol Wrapper - connected telemetry requires a new identity for each frame",
          "[wandererastro][switch][unit][fake]") {
    const std::string valid = kBoxFrame;
    const auto identity_end = valid.find('A');
    REQUIRE(identity_end != std::string::npos);
    std::string headerless = valid.substr(identity_end + 1);
    const auto volts = headerless.find("A13.10A");
    REQUIRE(volts != std::string::npos);
    headerless.replace(volts + 1, 5, "9.90");

    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer box(valid + headerless, std::chrono::milliseconds(20));
    std::atomic<unsigned> frames{0};
    std::atomic<bool> invalid_published{false};
    wanderer::WandererBoxProtocolWrapper wrapper(clock);
    wrapper.set_frame_hook_for_testing([&] {
        // The hook runs before publication, so it sees the preceding cached frame.
        if (wrapper.get_state().input_voltage != 13.1) invalid_published.store(true);
        frames.fetch_add(1);
    });
    REQUIRE(wrapper.connect(box_config(box.slave_path())) == "ZXWBProV3");
    REQUIRE(wait_until([&] { return frames.load() >= 5; }, std::chrono::seconds(5)));
    CHECK_FALSE(invalid_published.load());
    CHECK(wrapper.get_state().input_voltage == 13.1);
    wrapper.disconnect();
}

// Falsified by: wandererastro_box_protocol_wrapper.cpp connect() not warning about firmware below
// kBoxCalibratedPowerMinFirmware.
TEST_CASE("WandererAstro Box Protocol Wrapper - firmware before calibrated power readings connects with a warning",
          "[wandererastro][switch][unit][fake]") {
    std::vector<std::string> warnings;
    std::mutex mutex;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Warn,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           std::lock_guard<std::mutex> lock(mutex);
                                           warnings.emplace_back(message);
                                       });
    alpacacore::test::FakeTaskClock clock;
    wanderer::WandererBoxProtocolWrapper wrapper(clock);
    const int firmware = GENERATE(20240101, wanderer::kBoxCalibratedPowerMinFirmware);
    CAPTURE(firmware);
    std::string frame = kBoxFrame;
    const auto version_at = frame.find("20250410");
    REQUIRE(version_at != std::string::npos);
    frame.replace(version_at, 8, std::to_string(firmware));
    alpacacore::test::FakeSerialStreamer box(frame, std::chrono::milliseconds(20));
    CHECK(wrapper.connect(box_config(box.slave_path())) == "ZXWBProV3");
    CHECK(wrapper.is_connected());
    wrapper.disconnect();
    CHECK_FALSE(wrapper.get_firmware_date().has_value());
    std::lock_guard<std::mutex> lock(mutex);
    const std::string expected = "WandererBox firmware " + std::to_string(firmware) +
                                 " predates calibrated power readings (min 20240216); consider a firmware upgrade";
    const bool warned = std::find(warnings.begin(), warnings.end(), expected) != warnings.end();
    CHECK(warned == (firmware < wanderer::kBoxCalibratedPowerMinFirmware));
}

// Falsified by: wandererastro_box_protocol_wrapper.cpp format_firmware_date formatting an implausible firmware date
// as YYYY-MM-DD.
TEST_CASE("WandererAstro Box Protocol Wrapper - a second connect is refused and the firmware date is read",
          "[wandererastro][switch][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    wanderer::WandererBoxProtocolWrapper wrapper(clock);
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(20));
    wrapper.connect(box_config(box.slave_path()));
    CHECK(wrapper.get_firmware_date() == "2025-04-10");
    require_alpaca_error([&] { wrapper.connect(box_config(box.slave_path())); },
                         alpacacore::AlpacaError::InvalidOperation);
    CHECK(wrapper.is_connected());
    wrapper.disconnect();

    alpacacore::test::FakeSerialStreamer odd(
        "ZXWBProV3A20251399A-127.00A-127.00A-127.00A45.20A21.30A1.50A0.20A0.30A13.10A1A1A1A1A1A1A0A0A0A1A1A120A\n",
        std::chrono::milliseconds(20));
    wrapper.connect(box_config(odd.slave_path()));
    CHECK(wrapper.get_firmware_date() == "20251399");
    wrapper.disconnect();
}

// Falsified by: wandererastro_box_protocol_wrapper.cpp rejecting month 1 as a formatted date.
TEST_CASE("WandererAstro Box Protocol Wrapper - formats firmware date boundaries",
          "[wandererastro][switch][unit][fake]") {
    const std::pair<std::string_view, std::string_view> dates[] = {
        {"20250115", "2025-01-15"}, {"20251215", "2025-12-15"}, {"20250401", "2025-04-01"},
        {"20250731", "2025-07-31"}, {"20251231", "2025-12-31"},
    };
    for (const auto& [firmware, formatted] : dates) {
        CAPTURE(firmware);
        std::string frame = kBoxFrame;
        const auto version_position = frame.find("20250410");
        REQUIRE(version_position != std::string::npos);
        frame.replace(version_position, firmware.size(), firmware);

        alpacacore::test::FakeTaskClock clock;
        alpacacore::test::FakeSerialStreamer box(frame, std::chrono::milliseconds(20));
        wanderer::WandererBoxProtocolWrapper wrapper(clock);
        REQUIRE(wrapper.connect(box_config(box.slave_path())) == "ZXWBProV3");
        CHECK(wrapper.get_firmware_date() == formatted);
    }
}

// Falsified by: wandererastro_box_protocol_wrapper.cpp parse_frame_fields substituting a nonzero current for NaN.
TEST_CASE("WandererAstro Box Protocol Wrapper - absent sensor readings stay finite",
          "[wandererastro][switch][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer box(
        "ZXWBProV3A20250410AnanAnanAnanAnanAnanAnanAnanAnanAnanA1A1A1A1A1A1A0A0A0A1A1AnanA\n",
        std::chrono::milliseconds(20));
    wanderer::WandererBoxProtocolWrapper wrapper(clock);
    REQUIRE(wrapper.connect(box_config(box.slave_path())) == "ZXWBProV3");

    const auto state = wrapper.get_state();
    REQUIRE(state.valid);
    for (const auto temperature : state.probe_temps) CHECK(temperature == -127.0);
    CHECK(state.ambient_temp == -127.0);
    CHECK(state.dew_point == -127.0);
    CHECK(state.humidity == 0.0);
    CHECK(state.total_current == 0.0);
    CHECK(state.v19_current == 0.0);
    CHECK(state.adj_current == 0.0);
    CHECK(state.input_voltage == 0.0);
    CHECK(state.dc3_4_voltage == 0.0);
    wrapper.disconnect();
}

// Falsified by: wandererastro_box_protocol_wrapper.cpp frame_parser() clearing a token at the 64-byte limit.
TEST_CASE("WandererAstro Box Protocol Wrapper - retains a full length numeric token",
          "[wandererastro][switch][unit][fake]") {
    const auto frame_with_voltage = [](std::string voltage) {
        voltage.resize(64, '0');
        std::string frame = kBoxFrame;
        frame.replace(frame.find("13.10"), 5, voltage);
        return frame;
    };
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer box(frame_with_voltage("12.5"), std::chrono::milliseconds(20));
    wanderer::WandererBoxProtocolWrapper wrapper(clock);
    REQUIRE(wrapper.connect(box_config(box.slave_path(), 1)) == "ZXWBProV3");
    CHECK(wrapper.get_state().input_voltage == 12.5);

    box.set_frame(frame_with_voltage("11.5"));
    REQUIRE(wait_until([&] { return wrapper.get_state().input_voltage == 11.5; }, std::chrono::seconds(5)));
    CHECK(wrapper.get_state().valid);
    wrapper.disconnect();
}

TEST_CASE("WandererAstro Box Protocol Wrapper - Serial discovery discards frames queued before the probe",
          "[wandererastro][switch][unit][fake][autodetect]") {
    alpacacore::test::FakeUsbSerialTree tree;
    const alpacacore::test::wanderer::ScopedScanRoots roots(wanderer::set_wandererbox_scan_roots_for_testing, tree);
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(20));
    tree.add_linked_port("ttyUSB0", box.slave_path(), "1a86", "", "USB Serial");
    REQUIRE(alpacacore::test::wanderer::stage_stale_frame(box, kOtherBoxFrame));

    const auto found = wanderer::enumerate_wandererbox_ports();
    REQUIRE(found.size() == 1);
    CHECK(found.front().port_path == box.slave_path());
    CHECK(found.front().firmware_version == 20250501);
}

// Falsified by: wandererastro_box_protocol_wrapper.cpp await_frame() ending the probe at the first overlong token or
// the first malformed frame.
TEST_CASE("WandererAstro Box Protocol Wrapper - Serial discovery skips a malformed frame and an overlong token",
          "[wandererastro][switch][unit][fake][autodetect]") {
    alpacacore::test::FakeUsbSerialTree tree;
    const alpacacore::test::wanderer::ScopedScanRoots roots(wanderer::set_wandererbox_scan_roots_for_testing, tree);
    std::string malformed = kBoxFrame;
    malformed.replace(malformed.find("45.20"), 5, "bad");
    malformed.pop_back();  // no newline: the next token must start at its identity
    // 65 bytes without an 'A' are one overlong token, dropped whole.
    alpacacore::test::FakeSerialStreamer box(malformed + std::string(65, 'x') + kBoxFrame,
                                             std::chrono::milliseconds(20));
    tree.add_linked_port("ttyUSB0", box.slave_path(), "1a86", "", "USB Serial");

    const auto found = wanderer::enumerate_wandererbox_ports();
    REQUIRE(found.size() == 1);
    CHECK(found.front().port_path == box.slave_path());
    CHECK(found.front().firmware_version == 20250410);
}

// Falsified by: wandererastro_stream_session.cpp handshake() leaving old frame bytes queued.
TEST_CASE("WandererAstro Box Protocol Wrapper - Connect flushes queued status from before the session",
          "[wandererastro][switch][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(20));
    REQUIRE(alpacacore::test::wanderer::stage_stale_frame(box, kOtherBoxFrame));
    wanderer::WandererBoxProtocolWrapper wrapper(clock);
    REQUIRE(wrapper.connect(box_config(box.slave_path())) == "ZXWBProV3");
    CHECK(wrapper.get_firmware_date() == "2025-05-01");
    CHECK(wrapper.get_state().input_voltage == 12.0);
    wrapper.disconnect();
}

// Falsified by: wandererastro_box_protocol_wrapper.cpp parse_frame_fields computing dew point at -100 °C.
TEST_CASE("WandererAstro Box Protocol Wrapper - unusable dew point is reported as unavailable",
          "[wandererastro][switch][unit][fake]") {
    const std::string ambient = GENERATE(std::string("-100.0"), std::string("1e308"));
    std::string frame = kBoxFrame;
    frame.replace(frame.find("21.30"), 5, ambient);
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer box(frame, std::chrono::milliseconds(20));
    wanderer::WandererBoxProtocolWrapper wrapper(clock);
    REQUIRE(wrapper.connect(box_config(box.slave_path())) == "ZXWBProV3");
    CHECK(wrapper.get_state().dew_point == -127.0);
    wrapper.disconnect();
}

// Falsified by: wandererastro_box_protocol_wrapper.cpp frame_parser() retaining field values across identity tokens.
TEST_CASE("WandererAstro Box Protocol Wrapper - a new identity drops an incomplete status frame",
          "[wandererastro][switch][unit][fake]") {
    const std::string partial = "ZXWBProV3A20250410A1A2A3A\n";
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer box(partial + kBoxFrame, std::chrono::milliseconds(20));
    wanderer::WandererBoxProtocolWrapper wrapper(clock);
    REQUIRE(wrapper.connect(box_config(box.slave_path())) == "ZXWBProV3");
    CHECK(wrapper.get_state().input_voltage == 13.1);

    box.set_frame(partial + kOtherBoxFrame);
    REQUIRE(wait_until([&] { return wrapper.get_state().input_voltage == 12.0; }, std::chrono::seconds(5)));
    CHECK(wrapper.get_state().valid);
    wrapper.disconnect();
}

// Falsified by: wandererastro_box_switch_driver.cpp set_switch_value recording the commanded value before
// dispatch_write() succeeds.
TEST_CASE("WandererAstro Box Switch Driver - a write or read that fails on a live port changes nothing it reports",
          "[wandererastro][switch][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(300));
    const std::string port = box.slave_path();
    const auto before = alpacacore::test::fds_open_on(port);
    auto driver = wanderer::create_wandererastro_box_switch(0, port, 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_switch_value(2) == 1.0);
    const int fd = box_fd(port, before);
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::replace_fd_with_eventfd(fd));

    CHECK(alpaca_error_message([&] { driver->set_switch_value(2, 0.0); }, alpacacore::AlpacaError::DriverException) ==
          "Serial write failed: " + alpacacore::util::errno_string(EINVAL));
    CHECK(driver->get_switch_value(2) == 1.0);  // the frame's value: nothing was commanded
    CHECK(driver->get_connected());

    const std::uint64_t one = 1;
    REQUIRE(::write(fd, &one, sizeof(one)) == static_cast<ssize_t>(sizeof(one)));  // the reads fail with EINVAL now
    REQUIRE(clock.wait_for_now_calls(clock.now_calls() + 2, std::chrono::seconds(5)));
    REQUIRE(alpacacore::test::wanderer::advance_one_pass(clock, std::chrono::milliseconds(10001)));
    CHECK(driver->get_link_fault().find("last read error: " + alpacacore::util::errno_string(EINVAL)) !=
          std::string::npos);
    CHECK(driver->get_connected());
    CHECK_NOTHROW(driver->set_connected(false));
}

// Falsified by: wandererastro_stream_session.cpp read_pass not re-checking link_lost_ before a frame lands,
// so a frame read across a write's loss refills the cleared cache.
TEST_CASE("WandererAstro Box Protocol Wrapper - a frame read across a write's loss leaves the cache cleared",
          "[wandererastro][switch][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(20));
    const std::string port = box.slave_path();
    const auto before = alpacacore::test::fds_open_on(port);
    wanderer::WandererBoxProtocolWrapper wrapper(clock);
    std::atomic<int> fd{-1};
    std::atomic<bool> armed{false};
    std::atomic<int> write_code{0};
    std::atomic<bool> fired{false};
    wrapper.set_frame_hook_for_testing([&] {
        if (!armed.exchange(false)) return;
        alpacacore::test::replace_fd_on_tty(fd.load(), port, O_RDONLY);
        write_code.store(alpacacore::test::worker_code_of([&] { wrapper.set_dc3_4(true); }));
        fired.store(true);
    });
    wrapper.connect(box_config(port));
    fd.store(box_fd(port, before));
    REQUIRE(fd.load() >= 0);
    armed.store(true);

    REQUIRE(wait_until([&] { return fired.load(); }, std::chrono::seconds(5)));
    CHECK(write_code.load() == alpacacore::AlpacaError::NotConnected);
    REQUIRE(wait_until([&] { return !alpacacore::util::is_serial_port_in_use(port); }, std::chrono::seconds(5)));
    CHECK_FALSE(wrapper.link_alive());
    CHECK_FALSE(wrapper.get_state().valid);
    CHECK_FALSE(wrapper.get_firmware_date().has_value());
    CHECK(wrapper.link_fault() == "Serial link lost (errno 9)");
    CHECK(alpaca_error_message([&] { wrapper.set_dc3_4(true); }, alpacacore::AlpacaError::NotConnected) ==
          "WandererBox link lost; Connect again once the box is back");
    wrapper.disconnect();
    CHECK(wrapper.link_alive());
}

// Falsified by: wandererastro_box_switch_driver.cpp set_connected not checking protocol_.link_alive() after the
// wrapper connect, so a session that died on the way up is published.
TEST_CASE("WandererAstro Box Switch Driver - a link lost between the wrapper connect and the publish fails it",
          "[wandererastro][switch][unit][fake][link-lost]") {
    // An unlisted Pro version: the driver warns on the connect thread after the wrapper connect, with no lock held.
    alpacacore::test::FakeSerialStreamer box(
        "ZXWBProV4A20250410A-127.00A-127.00A-127.00A45.20A21.30A1.50A0.20A0.30A13.10A1A1A1A1A1A1A0A0A0A1A1A120A\n",
        std::chrono::milliseconds(20));
    const std::string port = box.slave_path();
    auto driver = wanderer::create_wandererastro_box_switch(0, port);
    std::atomic<bool> cut{false};
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Warn, [&](alpacacore::logging::LogLevel, std::string_view message) {
            if (message.rfind("Box reports an unlisted model", 0) != 0) return;
            box.sever_link();
            cut.store(wait_until([&] { return !driver->get_link_fault().empty(); }, std::chrono::seconds(5)));
        });
    CHECK(alpaca_error_message([&] { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected) ==
          "WandererBox link lost during connect");
    CHECK(cut.load());
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(port));
}

// Falsified by: wandererastro_box_switch_driver.cpp set_switch_value not refusing a value outside the switch range.
TEST_CASE("WandererAstro Box Switch Driver - a connected write outside the switch range is refused untouched",
          "[wandererastro][switch][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(20));
    auto driver = wanderer::create_wandererastro_box_switch(0, box.slave_path(), 19200, clock);
    driver->set_connected(true);
    CHECK(alpaca_error_message([&] { driver->set_switch_value(5, std::nan("")); },
                               alpacacore::AlpacaError::InvalidValue) == "Switch value must be a finite number");
    CHECK(alpaca_error_message([&] { driver->set_switch_value(5, 256.0); }, alpacacore::AlpacaError::InvalidValue) ==
          "Switch value out of range [0.000000, 255.000000]");
    CHECK(driver->get_switch_value(5) == 0.0);
    driver->set_connected(false);
    CHECK(box.commands().empty());
}

// Falsified by: wandererastro_box_switch_driver.cpp set_connected not returning when the connect task consumes a
// pending disconnect.
TEST_CASE("WandererAstro Box Switch Driver - a Disconnect recorded before the connect task runs keeps it down",
          "[wandererastro][switch][unit][fake]") {
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(20));
    auto driver = wanderer::create_wandererastro_box_switch(0, box.slave_path());
    alpacacore::test::Latch held;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message == "run_connection_task: entry connect=true") held.block();
                                       });
    driver->connect();
    REQUIRE(held.wait_entered());
    driver->set_connected(false);
    held.release();
    CHECK(wait_until([&] { return !driver->get_connecting(); }, std::chrono::seconds(5)));
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(box.slave_path()));
    CHECK(box.commands().empty());
}

// Falsified by: passing false as the live connection state when recording a synchronous Disconnect.
TEST_CASE("WandererAstro Box Switch Driver - synchronous Disconnect releases a live port during a pending Connect",
          "[wandererastro][switch][unit][fake]") {
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(20));
    alpacacore::test::Latch held;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message == "run_connection_task: entry connect=true") held.block();
                                       });
    auto driver = wanderer::create_wandererastro_box_switch(0, box.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(alpacacore::util::is_serial_port_in_use(box.slave_path()));

    driver->connect();
    REQUIRE(held.wait_entered());
    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(box.slave_path()));

    held.release();
    REQUIRE(wait_until([&] { return !driver->get_connecting(); }, std::chrono::seconds(5)));
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(box.slave_path()));
}

// Falsified by: wandererastro_box_switch_driver.cpp live_value reading the 19 V current as the DC3-4 current.
TEST_CASE("WandererAstro Box Switch Driver - every sensor reads its own frame field",
          "[wandererastro][switch][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(20));
    auto driver = wanderer::create_wandererastro_box_switch(0, box.slave_path(), 19200, clock);
    driver->set_connected(true);
    CHECK(driver->get_switch_value(14) == 13.1);  // input V
    CHECK(driver->get_switch_value(15) == 1.5);   // total A
    CHECK(driver->get_switch_value(16) == 0.2);   // 19 V A
    CHECK(driver->get_switch_value(17) == 0.3);   // DC3-4 A
    CHECK(driver->get_switch_value(18) == 21.3);  // ambient
    CHECK(driver->get_switch_value(19) == 45.2);  // humidity
    // Magnus at 21.3 °C and 45.2 % RH.
    CHECK(driver->get_switch_value(20) == Catch::Approx(8.94315).margin(0.001));
    for (int id = 21; id <= 23; ++id) CHECK(driver->get_switch_value(id) == -127.0);  // probes 1-3 unconnected
    driver->set_connected(false);
}

// Falsified by: wandererastro_stream_session.cpp lose_link_locked delete the link_lost_at_.note(clock_.now()) call (no
// stamp at the loss); wandererastro_stream_session.cpp handshake delete the link_lost_at_.consume() call (the relink
// keeps the stamp).
TEST_CASE(
    "WandererAstro Box Switch Driver - a lost link is stamped once on the task clock and the next Connect clears it",
    "[wandererastro][switch][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(300));
    alpacacore::test::FakeSerialStreamer replugged(kReplugBoxFrame, std::chrono::milliseconds(300));
    alpacacore::test::FakeSerialStreamer replugged_again(kReplugBoxFrame, std::chrono::milliseconds(300));
    alpacacore::test::ReplugPort port(box);
    auto driver =
        alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, port.path.string(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK_FALSE(alpacacore::vendor::wandererastro::consume_link_lost_at_for_testing(*driver).has_value());

    const auto lost_at = clock.now();
    box.sever_link();
    REQUIRE(wait_until_box([&] { return !driver->get_connected(); }, std::chrono::milliseconds(2000)));
    clock.advance(std::chrono::minutes(5));
    require_alpaca_error([&]() { driver->get_switch_value(14); }, alpacacore::AlpacaError::NotConnected);  // again
    CHECK(alpacacore::vendor::wandererastro::consume_link_lost_at_for_testing(*driver) == lost_at);

    // A loss that stands unconsumed is cleared by the relink's Connect.
    port.replug(replugged);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    replugged.sever_link();
    REQUIRE(wait_until_box([&] { return !driver->get_connected(); }, std::chrono::milliseconds(2000)));
    port.replug(replugged_again);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK_FALSE(alpacacore::vendor::wandererastro::consume_link_lost_at_for_testing(*driver).has_value());
    driver->set_connected(false);
}

namespace {
// A task clock that holds a now() call made once the driver reads as disconnected, so a case can move time between the
// moment a loss shows and the moment the driver stamps it.
class HoldNowWhenLostClock final : public alpacacore::util::TaskClock {
public:
    explicit HoldNowWhenLostClock(alpacacore::test::FakeTaskClock& inner) : inner_(inner) {}
    clock::time_point now() const override {
        auto* driver = driver_.load();
        if (driver != nullptr && !driver->get_connected()) held.block();
        return inner_.now();
    }
    bool wait_for(std::unique_lock<std::mutex>& lock, std::condition_variable& cv, std::chrono::nanoseconds timeout,
                  const std::function<bool()>& pred) override {
        return inner_.wait_for(lock, cv, timeout, pred);
    }
    void sleep_for(std::chrono::nanoseconds duration) override { inner_.sleep_for(duration); }
    void watch(alpacacore::AlpacaDriver* driver) { driver_.store(driver); }
    mutable alpacacore::test::Latch held;

private:
    alpacacore::test::FakeTaskClock& inner_;
    std::atomic<alpacacore::AlpacaDriver*> driver_{nullptr};
};
}  // namespace

// Falsified by: wandererastro_stream_session.cpp lose_link_locked() storing link_lost_ before it reads the clock
// for link_lost_at_, so a client that sees the loss and moves time stamps a later instant.
TEST_CASE("WandererAstro Box Switch Driver - the loss stamp is taken before the loss shows",
          "[wandererastro][switch][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock inner;
    HoldNowWhenLostClock clock(inner);
    alpacacore::test::FakeSerialStreamer box(kBoxFrame, std::chrono::milliseconds(300));
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, box.slave_path(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    clock.watch(driver.get());

    const auto lost_at = inner.now();
    box.sever_link();
    REQUIRE(wait_until_box([&] { return !driver->get_connected(); }, std::chrono::milliseconds(2000)));
    inner.advance(std::chrono::minutes(5));
    clock.held.release();
    clock.watch(nullptr);
    driver->set_connected(false);  // joins the reader, which notes the stamp
    CHECK(alpacacore::vendor::wandererastro::consume_link_lost_at_for_testing(*driver) == lost_at);
}
