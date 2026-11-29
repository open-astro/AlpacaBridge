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

#include <functional>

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
    CHECK_NOTHROW(driver->set_connected(false));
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
    require_alpaca_error([&]() { wrapper.set_pwm(4, 128); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { wrapper.set_pwm(5, 256); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { wrapper.set_dc3_4_voltage(4.9); }, alpacacore::AlpacaError::InvalidValue);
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
    CHECK_FALSE(driver->get_link_fault().empty());  // surfaced to the management listing
    require_alpaca_error([&]() { (void)driver->get_switch_value(14); }, alpacacore::AlpacaError::DriverException);
    require_alpaca_error([&]() { (void)driver->get_switch(7); }, alpacacore::AlpacaError::DriverException);
    require_alpaca_error([&]() { driver->set_switch(7, false); }, alpacacore::AlpacaError::DriverException);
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

// Falsified by: wandererastro_box_protocol_wrapper.cpp await_frame retries a hangup to the deadline
TEST_CASE("WandererAstro Box Switch Driver - Connect fails at once when the port hangs up mid-wait",
          "[wandererastro][switch][unit][fake]") {
    // No frame for 60 s; the master closes 300 ms in. await_frame's budget is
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

// #2204: Falsified by: wandererastro_box_protocol_wrapper.cpp await_frame() matching only kBoxProV3ModelToken.
TEST_CASE("WandererAstro Box Switch Driver - another Pro version connects under a generic name (#2204)",
          "[wandererastro][switch][unit][fake]") {
    alpacacore::test::FakeSerialStreamer box(
        "ZXWBProV4A20250410A-127.00A-127.00A-127.00A45.20A21.30A1.50A0.20A0.30A13.10A1A1A1A1A1A1A0A0A0A1A1A120A\n",
        std::chrono::milliseconds(50));
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_box_switch(0, box.slave_path());
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(driver->get_name() == "WandererAstro Switch");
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

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_box_protocol_wrapper.cpp reader_loop treating a
// hangup errno as a plain read error for the silence latch (no end_link_from_reader call).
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

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_box_protocol_wrapper.cpp check_link_silence never
// asking link_.fault_stale(now), so the fault stands with Connected true.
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

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_box_protocol_wrapper.cpp disconnect not clearing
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

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_box_protocol_wrapper.cpp:506 set_usb sending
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
