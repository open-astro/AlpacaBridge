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
#include <alpacacore/vendor/wandererastro/wandererastro_filterwheel_driver.h>
#include <alpacacore/vendor/wandererastro/wandererastro_filterwheel_protocol_wrapper.h>
#include <alpacacore/version.h>

#include <functional>
#include <system_error>
#include <thread>

#include "catch2_compat.h"
#include "deferred_connect_cases.h"
#include "driver_rig.h"

namespace {

using alpacacore::test::require_alpaca_error;

}  // namespace

TEST_CASE("WandererAstro FilterWheel Driver - Defaults", "[wandererastro][filterwheel][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_filterwheel_by_index(0, 0);

    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::FilterWheel);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    // No model known before connect — generic vendor name.
    CHECK(driver->get_name() == "WandererAstro Filter Wheel");
    // The whole lineup is 8-slot, so names/offsets are sized at construction.
    CHECK(driver->get_names().size() == 8);
    CHECK(driver->get_focus_offsets().size() == 8);
    CHECK(driver->get_names()[0] == "Filter 1");
    CHECK(driver->get_names()[7] == "Filter 8");
    CHECK(driver->get_focus_offsets()[0] == 0);
}

TEST_CASE("WandererAstro FilterWheel Driver - Device metadata", "[wandererastro][filterwheel][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_filterwheel_by_index(3, 0);

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "WandererAstro SFW Filter Wheel Driver");
    CHECK(driver->get_driver_info() == "AlpacaCore WandererAstro FilterWheel Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 3);
    CHECK(driver->get_unique_id() == "WANDERERASTRO_FILTERWHEEL_3");
    // No firmware known before the first streamed status frame.
    CHECK(!driver->get_device_firmware().has_value());
}

TEST_CASE("WandererAstro FilterWheel Driver - Not connected throws", "[wandererastro][filterwheel][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_filterwheel(1, "/dev/null");

    REQUIRE(driver->get_connected() == false);
    require_alpaca_error([&]() { driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_position(3); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("WandererAstro FilterWheel Driver - Unsupported actions", "[wandererastro][filterwheel][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_filterwheel_by_index(0, 0);

    CHECK(driver->get_supported_actions().empty());
    CHECK(driver->can_action("anything") == false);
    require_alpaca_error([&]() { driver->action("test", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("test", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_bool("test", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_string("test", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("WandererAstro FilterWheel Driver - Device Number Assignment", "[wandererastro][filterwheel][unit]") {
    auto driver0 = alpacacore::vendor::wandererastro::create_wandererastro_filterwheel_by_index(0, 0);
    auto driver1 = alpacacore::vendor::wandererastro::create_wandererastro_filterwheel_by_index(1, 0);
    auto driver5 = alpacacore::vendor::wandererastro::create_wandererastro_filterwheel_by_index(5, 0);

    CHECK(driver0->get_device_number() == 0);
    CHECK(driver1->get_device_number() == 1);
    CHECK(driver5->get_device_number() == 5);
    CHECK(driver0->get_unique_id() != driver1->get_unique_id());
}

TEST_CASE("WandererAstro FilterWheel Driver - Value range validation", "[wandererastro][filterwheel][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_filterwheel_by_index(0, 0);

    // The slot count is fixed for the whole lineup, so the full Position range
    // is validated BEFORE the connection check — an out-of-range position is
    // unconditionally invalid and testable without hardware.
    require_alpaca_error([&]() { driver->set_position(-1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_position(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_position(8); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_position(100); }, alpacacore::AlpacaError::InvalidValue);

    // Names / FocusOffsets must be exactly 8 entries.
    require_alpaca_error([&]() { driver->set_names({"L", "R", "G", "B"}); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_focus_offsets({1, 2, 3}); }, alpacacore::AlpacaError::InvalidValue);

    // A failed set_names must leave the existing names untouched (staged copy).
    CHECK(driver->get_names()[0] == "Filter 1");
}

TEST_CASE("WandererAstro FilterWheel Driver - Names and offsets semantics", "[wandererastro][filterwheel][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_filterwheel_by_index(0, 0);

    // Full 8-name set round-trips.
    driver->set_names({"L", "R", "G", "B", "Ha", "OIII", "SII", "Clear"});
    CHECK(driver->get_names()[4] == "Ha");
    CHECK(driver->get_names()[7] == "Clear");

    // Empty entries fall back to positional defaults.
    driver->set_names({"L", "", "G", "", "Ha", "", "SII", ""});
    CHECK(driver->get_names()[1] == "Filter 2");
    CHECK(driver->get_names()[3] == "Filter 4");

    // Single-token shorthand expands to per-slot single-character names when
    // its length matches the slot count (matches the ZWO/PlayerOne drivers).
    driver->set_names({"LRGBSHOC"});
    CHECK(driver->get_names().size() == 8);
    CHECK(driver->get_names()[0] == "L");
    CHECK(driver->get_names()[7] == "C");

    // Focus offsets round-trip.
    driver->set_focus_offsets({10, 20, 30, 40, 50, 60, 70, 80});
    CHECK(driver->get_focus_offsets()[2] == 30);
    CHECK(driver->get_focus_offsets()[7] == 80);
}

TEST_CASE("WandererAstro FilterWheel Driver - State machine", "[wandererastro][filterwheel][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_filterwheel_by_index(0, 0);

    REQUIRE(driver->get_connecting() == false);

    // Platform 7 DeviceState: while disconnected the Position getter throws and
    // is omitted, and TimeStamp itself is withheld too, leaving the
    // ASCOM-required empty list; there must be no non-compliant
    // "Connected" entry.
    const auto state = driver->get_device_state();
    bool has_timestamp = false;
    for (const auto& entry : state) {
        REQUIRE(entry.name != "Connected");
        REQUIRE(entry.name != "Position");  // omitted, not fabricated, when unknown
        if (entry.name == "TimeStamp") {
            has_timestamp = true;
        }
    }
    REQUIRE_FALSE(has_timestamp);
}

TEST_CASE("WandererAstro FilterWheel Protocol Wrapper - Disconnected behavior", "[wandererastro][filterwheel][unit]") {
    alpacacore::vendor::wandererastro::WandererFilterWheelProtocolWrapper wrapper;

    REQUIRE(wrapper.is_connected() == false);
    CHECK(!wrapper.get_firmware_date().has_value());

    const auto status = wrapper.get_status();
    CHECK(status.valid == false);
    CHECK(status.position == 0);

    // Slot range is validated before the connection check ([1, 8], 1-based on
    // the wire), so the boundary is testable without hardware.
    require_alpaca_error([&]() { wrapper.select_filter(0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { wrapper.select_filter(9); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { wrapper.select_filter(1); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { wrapper.select_filter(8); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { wrapper.calibrate(); }, alpacacore::AlpacaError::NotConnected);

    // Connecting to a missing port must fail with NotConnected and leave the
    // wrapper disconnected.
    alpacacore::vendor::wandererastro::FilterWheelConnectionConfig config;
    config.serial_port = "/nonexistent/wanderer-filterwheel-test-port";
    config.serial_timeout_s = 1;
    require_alpaca_error([&]() { wrapper.connect(config); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE(wrapper.is_connected() == false);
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
bool wait_until_sfw(Pred pred, std::chrono::milliseconds limit) {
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

// <model>A<fw>A<position>A<letters>A<8 per-filter fields>A<deviceID>A
const char* const kSfwFrame = "WSFW368A20260124A3ABCDEFGHIA0A0A0A0A0A0A0A0A1A\n";

TEST_CASE("WandererAstro FilterWheel Driver - Silent link refuses Position and moves (issue #237)",
          "[wandererastro][filterwheel][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    alpacacore::test::FakeSerialStreamer wheel(kSfwFrame, std::chrono::milliseconds(300));
    auto driver =
        alpacacore::vendor::wandererastro::create_wandererastro_filterwheel(0, wheel.slave_path(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_position() == 2);  // wire slot 3 -> Alpaca 2

    wheel.set_muted(true);
    auto position_throws = [&] {
        try {
            (void)driver->get_position();
            return false;
        } catch (const alpacacore::AlpacaException&) {
            return true;
        }
    };
    REQUIRE(drain_after_mute(wheel, clock));
    // The 10 s limit is inclusive: exactly 10 s of silence still serves the cache.
    REQUIRE(advance_one_pass(clock, std::chrono::seconds(10)));
    CHECK(driver->get_position() == 2);
    // One millisecond more latches the fault.
    REQUIRE(advance_one_pass(clock, std::chrono::milliseconds(1)));
    const auto sent_before = wheel.commands().size();
    CHECK(position_throws());
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault() == "no status frame for 10 s");
    require_alpaca_error([&]() { (void)driver->get_position(); }, alpacacore::AlpacaError::DriverException);
    require_alpaca_error([&]() { driver->set_position(5); }, alpacacore::AlpacaError::DriverException);
    // No move went on the wire while faulted: a move to Alpaca 5 is wire slot 6, sent as 2000 + slot.
    REQUIRE(wheel.wait_for_quiet(std::chrono::seconds(5)));  // the streamer has read whatever was written
    CHECK_FALSE(wheel.received("2006"));
    CHECK(wheel.commands().size() == sent_before);
    // Names and offsets are driver-side and keep answering.
    CHECK(driver->get_names().size() == 8);

    wheel.set_muted(false);
    CHECK(wait_until_sfw([&] { return !position_throws(); }, std::chrono::milliseconds(3000)));
    CHECK(driver->get_position() == 2);
    CHECK(driver->get_link_fault().empty());
    CHECK_NOTHROW(driver->set_connected(false));
}

// #2145 rig check, 2026-12-05: the SFW36S sends nothing at all while it moves, and the first move after
// a connect (which homes the wheel first) stayed silent for up to 19.1 s. With the 10 s limit the
// end of that move read as a dead link. While a commanded move has not reported its slot the limit is
// 30 s; once the wheel reports the slot, idle silence is held to 10 s again.
TEST_CASE("WandererAstro FilterWheel Driver - A move silent past 10 s reads as moving and not as a dead link",
          "[wandererastro][filterwheel][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    alpacacore::test::FakeSerialStreamer wheel(kSfwFrame, std::chrono::milliseconds(300));
    auto driver =
        alpacacore::vendor::wandererastro::create_wandererastro_filterwheel(0, wheel.slave_path(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(driver->get_position() == 2);  // wire slot 3

    driver->set_position(6);  // wire slot 7; the wheel goes quiet for the move
    wheel.set_muted(true);
    REQUIRE(drain_after_mute(wheel, clock));
    REQUIRE(advance_one_pass(clock, std::chrono::milliseconds(10001)));
    CHECK(driver->get_position() == -1);  // still moving, not "communications compromised"
    CHECK(driver->get_link_fault().empty());
    // The move limit is inclusive too: 30 s of silence is still a move in progress.
    REQUIRE(advance_one_pass(clock, std::chrono::milliseconds(19999)));
    CHECK(driver->get_position() == -1);
    // Past it, a wheel that never comes back is a dead link even mid-move.
    REQUIRE(advance_one_pass(clock, std::chrono::milliseconds(1)));
    require_alpaca_error([&]() { (void)driver->get_position(); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(driver->get_link_fault().empty());

    // The wheel arrives: frames resume with the target slot, the fault clears, and Position reads it.
    wheel.set_frame("WSFW368A20260124A7ABCDEFGHIA0A0A0A0A0A0A0A0A1A\n");
    wheel.set_muted(false);
    CHECK(wait_until_sfw(
        [&] {
            try {
                return driver->get_position() == 6;
            } catch (const alpacacore::AlpacaException&) {
                return false;
            }
        },
        std::chrono::milliseconds(3000)));
    CHECK(driver->get_link_fault().empty());

    // Arrived, so idle silence latches at 10 s again.
    wheel.set_muted(true);
    REQUIRE(drain_after_mute(wheel, clock));
    REQUIRE(advance_one_pass(clock, std::chrono::milliseconds(10001)));
    require_alpaca_error([&]() { (void)driver->get_position(); }, alpacacore::AlpacaError::DriverException);
    CHECK_NOTHROW(driver->set_connected(false));
}

// #508 item 1: a saved serial entry with an empty portPath is registered so it stays listed; its
// connect refuses in words the operator can act on instead of opening "" or auto-detecting.
TEST_CASE("WandererAstro FilterWheel Driver - Connect with empty serial port names portPath",
          "[wandererastro][filterwheel][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_filterwheel(0, "");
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

TEST_CASE("WandererAstro FilterWheel Driver - asynchronous refusal tells the client which field is required",
          "[wandererastro][filterwheel][unit]") {
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_filterwheel(0, "");
    driver->connect();
    REQUIRE(alpacacore::test::wait_connect_task_done(*driver));

    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_last_connect_error().find("portPath is required") != std::string::npos);
}

TEST_CASE("WandererAstro FilterWheel Driver - known model tokens select the wheel name",
          "[wandererastro][filterwheel][unit][fake]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeTaskClock clock;
    SECTION("SFW36S") {
        alpacacore::test::FakeSerialStreamer device(kSfwFrame, 20ms);
        auto driver =
            alpacacore::vendor::wandererastro::create_wandererastro_filterwheel(0, device.slave_path(), 19200, clock);
        driver->set_connected(true);
        CHECK(driver->get_name() == "WandererAstro SFW36S");
        driver->set_connected(false);
        CHECK(driver->get_name() == "WandererAstro Filter Wheel");
    }
    SECTION("SFW50") {
        alpacacore::test::FakeSerialStreamer device("WSFW508A20260124A3ABCDEFGHIA0A0A0A0A0A0A0A0A1A\n", 20ms);
        auto driver =
            alpacacore::vendor::wandererastro::create_wandererastro_filterwheel(0, device.slave_path(), 19200, clock);
        driver->set_connected(true);
        CHECK(driver->get_name() == "WandererAstro SFW50");
    }
}

TEST_CASE("WandererAstro FilterWheel Driver - selecting the current slot sends no move",
          "[wandererastro][filterwheel][unit][fake]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer device(kSfwFrame, 20ms);
    auto driver =
        alpacacore::vendor::wandererastro::create_wandererastro_filterwheel(0, device.slave_path(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_position() == 2);

    driver->set_position(2);
    CHECK(driver->get_position() == 2);
    driver->set_position(3);

    // Once the fake received the later move, it has processed the earlier writes too.
    REQUIRE(wait_until_sfw([&] { return device.received("2004"); }, 5s));
    CHECK_FALSE(device.received("2003"));
    CHECK(driver->get_position() == -1);
}

// ---------------------------------------------------------------------------
// Issue #1202: the filter wheel opens its port through util::SerialLink, so a port
// another device holds is refused untouched, its own claim is released on
// disconnect, a retuned port cannot hang Disconnect, and a link-fault latch
// puts back line settings another program changed.
// ---------------------------------------------------------------------------

#include <alpacacore/util/serial_port_registry.h>

#include "fake_usb_serial_tree.h"
#include "wandererastro_serial_ownership_helpers.h"

// #2204: PIN (the WSFW prefix already accepts other versions; this keeps it accepting them under the generic name).
// Falsified by: wandererastro_filterwheel_protocol_wrapper.cpp token_is_model() matching only known wheels.
TEST_CASE("WandererAstro Filter Wheel - another SFW version connects under a generic name (#2204)",
          "[wandererastro][filterwheel][unit][fake]") {
    alpacacore::test::FakeSerialStreamer wheel("WSFW999A20260124A3ABCDEFGHIA0A0A0A0A0A0A0A0A1A\n",
                                               std::chrono::milliseconds(50));
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_filterwheel(0, wheel.slave_path());
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(driver->get_name() == "WandererAstro Filter Wheel");
    driver->set_connected(false);
}

// ---------------------------------------------------------------------------
// Decision 0009 (issue #1988): a hangup is a lost link at once, a silence fault
// standing for util::kLinkStalenessBound is one too, the loss reason is the one
// fault text until the next Connect or Disconnect, and only the client relinks.
// ---------------------------------------------------------------------------

#include <alpacacore/util/link_health.h>

namespace {

// kSfwFrame at slot 5, so a reconnect shows which wheel answered.
const char* const kReplugSfwFrame = "WSFW368A20260124A5ABCDEFGHIA0A0A0A0A0A0A0A0A1A\n";

}  // namespace

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_stream_session.cpp handshake() going on past a
// pass that ended the link, so it waits out serial_timeout_s.
TEST_CASE("WandererAstro FilterWheel Driver - Connect fails at once when the port hangs up mid-wait (#1988)",
          "[wandererastro][filterwheel][unit][fake][link-lost]") {
    // No frame for 60 s; the master closes 300 ms in. The connect waits up to
    // serial_timeout_s (5 s), so a connect that returns well before it saw the hangup.
    alpacacore::test::FakeSerialStreamer wheel(kSfwFrame, std::chrono::milliseconds(300), std::chrono::seconds(60));
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_filterwheel(0, wheel.slave_path(), 19200);
    std::thread severer([&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(300));  // real time: the cut lands mid-wait
        wheel.sever_link();
    });
    const auto started = std::chrono::steady_clock::now();
    require_alpaca_error([&]() { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected);
    const auto elapsed = std::chrono::steady_clock::now() - started;
    severer.join();
    CHECK(elapsed < std::chrono::milliseconds(2500));
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());  // a connect that never completed is not a lost session
}

// FakeSerialStreamer SFW wheel mode: the opt-in sfw_travel argument applies a move command after the travel time.
// The SFW ConformU factory uses the same travel (conformu_filterwheel_factories.h).
constexpr auto kSfwTravel = std::chrono::milliseconds(600);

TEST_CASE("FakeSerialStreamer - SFW mode moves the wheel after the travel time",
          "[wandererastro][filterwheel][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer wheel(kSfwFrame, std::chrono::milliseconds(20), std::chrono::milliseconds(0),
                                               kSfwTravel);
    auto driver =
        alpacacore::vendor::wandererastro::create_wandererastro_filterwheel(0, wheel.slave_path(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_position() == 2);

    driver->set_position(5);  // wire slot 6
    CHECK(wait_until_sfw([&] { return wheel.received("2006"); }, std::chrono::milliseconds(5000)));
    CHECK(driver->get_position() == -1);  // still travelling: the frame has not changed yet
    CHECK(wait_until_sfw([&] { return driver->get_position() == 5; }, std::chrono::milliseconds(5000)));
    REQUIRE(wheel.wait_for_quiet(std::chrono::seconds(5)));
    const auto commands_after_move = wheel.commands();
    driver->set_position(5);
    REQUIRE(wheel.wait_for_quiet(std::chrono::seconds(5)));
    CHECK(wheel.commands() == commands_after_move);
    CHECK_NOTHROW(driver->set_connected(false));
}

TEST_CASE("FakeSerialStreamer - the fixed frame ignores a move command by default",
          "[wandererastro][filterwheel][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer wheel(kSfwFrame, std::chrono::milliseconds(20));
    auto driver =
        alpacacore::vendor::wandererastro::create_wandererastro_filterwheel(0, wheel.slave_path(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    driver->set_position(5);
    REQUIRE(wait_until_sfw([&] { return wheel.received("2006"); }, std::chrono::milliseconds(5000)));
    // Three travel times of streamed frames: if the move mode were on by default, at the factory's travel, the wheel
    // would have landed by now.
    std::this_thread::sleep_for(3 * kSfwTravel);
    CHECK(driver->get_position() == -1);  // the target is never reached: the stream still says slot 3
    CHECK_NOTHROW(driver->set_connected(false));
}

// Issue #3469 rig check, 2026-12-14: with its 12 V off the SFW36S takes a move command, never moves, and keeps
// streaming its old slot, so the silence limit never fires; Position read -1 ("moving") for minutes. A move that has
// not reported its slot within 30 s now fails, and Position raises that until the next move or a reconnect.
// Falsified by: wandererastro_filterwheel_driver.cpp get_position() without the kMoveArrivalTimeout check (Position
// reads -1 past the deadline); set_position()'s already-there return not clearing move_fault_ (the move to the
// current slot still throws); fail_move_locked() not calling end_pending_move() (a silent wheel after the failure
// keeps the 30 s move silence limit, so no link fault at 10 s); set_position()'s move path not clearing it (a move to
// another slot straight after the failure still throws); the connect body in set_connected() not clearing it (the
// reconnected wheel still throws).
TEST_CASE("WandererAstro FilterWheel Driver - a move that never arrives fails after 30 s and the next move clears it",
          "[wandererastro][filterwheel][unit][fake][issue3469]") {
    alpacacore::test::FakeTaskClock clock;                                                 // outlives the driver
    alpacacore::test::FakeSerialStreamer wheel(kSfwFrame, std::chrono::milliseconds(20));  // never leaves slot 3
    auto driver =
        alpacacore::vendor::wandererastro::create_wandererastro_filterwheel(0, wheel.slave_path(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(driver->get_position() == 2);

    // Steps under the 10 s idle silence limit, each ending with a frame the reader took after the clock moved, so its
    // stamp is the new virtual time and silence never builds up across steps: only the move deadline can end the
    // move. The wheel is muted while the reader catches up: a slow reader never empties the queue of a live stream.
    const auto step = [&](std::chrono::milliseconds d) {
        REQUIRE(advance_one_pass(clock, d));
        REQUIRE(alpacacore::test::wanderer::wait_for_frames(wheel, 1));
        wheel.set_muted(true);
        REQUIRE(drain_after_mute(wheel, clock));
        wheel.set_muted(false);
    };
    driver->set_position(5);
    REQUIRE(wait_until_sfw([&] { return wheel.received("2006"); }, std::chrono::milliseconds(5000)));
    for (int i = 0; i < 4; ++i) {
        step(std::chrono::milliseconds(7500));
    }
    CHECK(driver->get_position() == -1);  // 30 s is still a move in progress
    step(std::chrono::milliseconds(1));
    std::string message;
    CHECK(alpacacore::test::error_code_of([&] { (void)driver->get_position(); }, &message) ==
          static_cast<int>(alpacacore::AlpacaError::DriverException));
    CHECK(message ==
          "Filter wheel move to position 5 did not arrive within 30 s: the wheel still reports position 2 "
          "(check the wheel's 12 V power)");
    require_alpaca_error([&]() { (void)driver->get_position(); }, alpacacore::AlpacaError::DriverException);  // kept
    CHECK(driver->get_connected());             // the link is fine: the wheel still streams
    CHECK(driver->get_link_fault().empty());    // a failed move is not a link fault
    CHECK(driver->get_device_state().empty());  // Position is not known, so DeviceState omits it

    // The failed move no longer counts as a move in progress, so idle silence is held to 10 s again, not 30 s.
    wheel.set_muted(true);
    REQUIRE(drain_after_mute(wheel, clock));
    REQUIRE(advance_one_pass(clock, std::chrono::milliseconds(10001)));
    require_alpaca_error([&]() { (void)driver->get_position(); }, alpacacore::AlpacaError::DriverException);
    CHECK(driver->get_link_fault() == "no status frame for 10 s");
    wheel.set_muted(false);
    REQUIRE(wait_until_sfw([&] { return driver->get_link_fault().empty(); }, std::chrono::milliseconds(3000)));

    // A move to the slot the wheel is on is a new move, already done: the failure no longer stands.
    driver->set_position(2);
    CHECK(driver->get_position() == 2);
    // A new move to the slot it cannot reach is in progress again, not the old failure.
    driver->set_position(5);
    CHECK(driver->get_position() == -1);
    for (int i = 0; i < 4; ++i) {
        step(std::chrono::milliseconds(7500));
    }
    step(std::chrono::milliseconds(1));
    require_alpaca_error([&]() { (void)driver->get_position(); }, alpacacore::AlpacaError::DriverException);
    // A move to another slot straight after the failure is in progress again, not the old failure.
    driver->set_position(4);
    CHECK(driver->get_position() == -1);
    for (int i = 0; i < 4; ++i) {
        step(std::chrono::milliseconds(7500));
    }
    step(std::chrono::milliseconds(1));
    require_alpaca_error([&]() { (void)driver->get_position(); }, alpacacore::AlpacaError::DriverException);
    // Selecting the current slot after a failed move sent nothing: the failed move no longer counts as running.
    CHECK_FALSE(wheel.received("2003"));

    // A reconnect clears it too.
    driver->set_connected(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_position() == 2);
    CHECK_NOTHROW(driver->set_connected(false));
}

// Issue #3912: the SFW sends nothing while it moves, so the last frame still names the slot it left. A move back to
// that slot has arrived only once a frame that began after the command says so.
TEST_CASE("WandererAstro FilterWheel Driver - a move back to the starting slot waits for a new frame",
          "[wandererastro][filterwheel][unit][fake][issue3912]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    alpacacore::test::FakeSerialStreamer wheel(kSfwFrame, std::chrono::milliseconds(20));
    auto driver =
        alpacacore::vendor::wandererastro::create_wandererastro_filterwheel(0, wheel.slave_path(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_position() == 2);  // wire slot 3
    // The wheel stops in the middle of a frame: its slot comes after the commands below.
    wheel.set_muted(true);
    REQUIRE(drain_after_mute(wheel, clock));
    wheel.set_frame("WSFW368A20260124A");
    wheel.set_muted(false);
    REQUIRE(alpacacore::test::wanderer::wait_for_frames(wheel, 1));
    wheel.set_muted(true);
    REQUIRE(drain_after_mute(wheel, clock));

    driver->set_position(4);
    driver->set_position(2);
    REQUIRE(wait_until_sfw([&] { return wheel.received("2003"); }, std::chrono::seconds(5)));
    CHECK(driver->get_position() == -1);

    SECTION("a frame begun before the command is not an arrival") {
        REQUIRE(advance_one_pass(clock, std::chrono::seconds(5)));
        wheel.set_frame("3A");
        wheel.set_muted(false);
        REQUIRE(alpacacore::test::wanderer::wait_for_frames(wheel, 1));
        wheel.set_muted(true);
        REQUIRE(drain_after_mute(wheel, clock));
        CHECK(driver->get_position() == -1);
        // Nor does it end the move's 30 s of allowed silence.
        REQUIRE(advance_one_pass(clock, std::chrono::milliseconds(10001)));
        CHECK(driver->get_link_fault().empty());
        CHECK(driver->get_position() == -1);
        // 30 s after the command, with the link still up: the slot in that frame is not reported as the wheel's.
        REQUIRE(advance_one_pass(clock, std::chrono::seconds(15)));
        CHECK(alpacacore::test::alpaca_error_message([&]() { (void)driver->get_position(); },
                                                     alpacacore::AlpacaError::DriverException) ==
              "Filter wheel move to position 2 did not arrive within 30 s: the wheel has sent no status since the "
              "command (check the wheel's 12 V power)");
    }
    SECTION("a new frame is") {
        wheel.set_frame(kSfwFrame);
        wheel.set_muted(false);
        CHECK(wait_until_sfw([&] { return driver->get_position() == 2; }, std::chrono::seconds(5)));
        // Arrived: idle silence is held to 10 s again.
        wheel.set_muted(true);
        REQUIRE(drain_after_mute(wheel, clock));
        REQUIRE(advance_one_pass(clock, std::chrono::milliseconds(10001)));
        CHECK(driver->get_link_fault() == "no status frame for 10 s");
    }
    SECTION("no frame at all ends in an error") {
        REQUIRE(advance_one_pass(clock, std::chrono::seconds(30)));
        CHECK(driver->get_position() == -1);
        REQUIRE(advance_one_pass(clock, std::chrono::milliseconds(1)));
        require_alpaca_error([&]() { (void)driver->get_position(); }, alpacacore::AlpacaError::DriverException);
    }
    driver->set_connected(false);
}

// Issue #3912: a client that never read Position after a move sees no difference when it selects that slot again: the
// wheel is there, so nothing is sent and Position is the slot at once, as before.
TEST_CASE("WandererAstro FilterWheel Driver - selecting the slot of an arrived move again is no new move",
          "[wandererastro][filterwheel][unit][fake][issue3912]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    alpacacore::test::FakeSerialStreamer wheel(kSfwFrame, std::chrono::milliseconds(20));
    auto driver =
        alpacacore::vendor::wandererastro::create_wandererastro_filterwheel(0, wheel.slave_path(), 19200, clock);
    driver->set_connected(true);
    driver->set_position(4);
    REQUIRE(wait_until_sfw([&] { return wheel.received("2005"); }, std::chrono::seconds(5)));
    wheel.set_frame("WSFW368A20260124A5ABCDEFGHIA0A0A0A0A0A0A0A0A1A\n");
    REQUIRE(alpacacore::test::wanderer::wait_for_frames(wheel, 3));
    wheel.set_muted(true);
    REQUIRE(drain_after_mute(wheel, clock));

    const auto sent = wheel.commands();
    driver->set_position(4);
    CHECK(driver->get_position() == 4);
    REQUIRE(wheel.wait_for_quiet(std::chrono::seconds(5)));
    CHECK(wheel.commands() == sent);
    // Another slot is a move, whatever the frame says.
    driver->set_position(3);
    CHECK(driver->get_position() == -1);
    CHECK(wait_until_sfw([&] { return wheel.received("2004"); }, std::chrono::seconds(5)));
    driver->set_connected(false);
}

TEST_CASE("WandererAstro FilterWheel Driver - a refused reader thread fails the Connect and frees the port",
          "[wandererastro][filterwheel][unit][fake][issue3912]") {
    alpacacore::test::FakeSerialStreamer wheel(kSfwFrame, std::chrono::milliseconds(20));
    auto driver = alpacacore::vendor::wandererastro::create_wandererastro_filterwheel(0, wheel.slave_path());
    auto& spawn = alpacacore::vendor::wandererastro::seams_for_testing(*driver).reader_spawn;
    spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::DriverException);
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(wheel.slave_path()));

    spawn.set([](std::function<void()> body) { return std::thread(std::move(body)); });
    driver->set_connected(true);
    CHECK(driver->get_position() == 2);
    CHECK_NOTHROW(driver->set_connected(true));  // already connected: nothing to do
    CHECK(driver->get_connected());
    driver->set_connected(false);
}

// ---------------------------------------------------------------------------
// Issue #2893: every line of the SFW wrapper and driver, through fakes: the
// auto-detect scan over a fake /dev and sysfs tree, the token parser's
// resynchronisation, the firmware floor, writes and reads that fail without
// losing the port, and the loss and connect races held at a test seam.
// ---------------------------------------------------------------------------

#include <alpacacore/util/serial_io.h>
#include <alpacacore/util/serial_link.h>
#include <fcntl.h>
#include <unistd.h>

#include <atomic>
#include <cstdint>
#include <future>
#include <set>

namespace {

namespace wanderer = alpacacore::vendor::wandererastro;
using alpacacore::test::alpaca_error_message;
using alpacacore::test::wait_until;

// An SFW50 at slot 5 with another firmware.
const char* const kSfw50Frame = "WSFW508A20260301A5ABCDEFGHIA0A0A0A0A0A0A0A0A1A\n";

wanderer::FilterWheelConnectionConfig wheel_config(const std::string& port, int timeout_s = 3) {
    wanderer::FilterWheelConnectionConfig config;
    config.serial_port = port;
    config.serial_timeout_s = timeout_s;
    return config;
}

int wheel_fd(const std::string& port, const std::set<int>& before) {
    return alpacacore::test::new_fd(before, alpacacore::test::fds_open_on(port));
}

}  // namespace

// The three cases above: Falsified by: wandererastro_filterwheel_driver.cpp dropping ALPACA_EXPOSE_CONNECT_ERROR(),
// naming an SFW50 "WandererAstro Filter Wheel", and sending a move for the slot the wheel is on.

// Falsified by: serial_scan.h ignoring raw ttyUSB nodes above 9 or probing a by-id port again as a raw node.
TEST_CASE("WandererAstro FilterWheel scan - lists wheels by-id and by raw node and skips what it must not open",
          "[wandererastro][filterwheel][autodetect]") {
    namespace util = alpacacore::util;
    alpacacore::test::FakeUsbSerialTree tree;
    alpacacore::test::FakeSerialStreamer by_id(kSfw50Frame, std::chrono::milliseconds(20));
    REQUIRE(alpacacore::test::wanderer::stage_stale_frame(by_id, kSfwFrame));
    alpacacore::test::FakeSerialStreamer no_descriptor(kSfwFrame, std::chrono::milliseconds(20));
    // LF is the only delimiter between this stale token and the next model.
    alpacacore::test::FakeSerialStreamer raw(std::string("junk\n") + kSfw50Frame, std::chrono::milliseconds(20));
    alpacacore::test::FakeSerialStreamer unnamed(kSfwFrame, std::chrono::milliseconds(20));
    alpacacore::test::FakeSerialStreamer ftdi(kSfwFrame, std::chrono::milliseconds(20));
    alpacacore::test::FakeSerialStreamer cover("WandererCoverV4ProA20240301A10.0A270.0A10.0A12.5A0A0A0\n",
                                               std::chrono::milliseconds(20));
    alpacacore::test::FakeSerialStreamer other_held(kSfwFrame, std::chrono::milliseconds(20));
    alpacacore::test::FakeSerialStreamer sibling(kSfwFrame, std::chrono::milliseconds(20));

    tree.add_linked_port("ttyUSB0", by_id.slave_path(), "1a86", "", "USB Serial", "usb-1a86_USB_Serial-if00-port0");
    const std::string not_a_tty = tree.add_port("ttyUSB2", "1a86", "", "USB Serial", "usb-1a86_CH341_file-if00");
    tree.add_by_id_link("usb-1a86_USB_Serial_gone-if00", (tree.dev() / "ttyUSB_gone").string());
    tree.add_by_id_link("usb-FTDI_FT232R_USB_UART-if00", unnamed.slave_path());
    tree.add_linked_port("ttyUSB1", raw.slave_path(), "1a86", "", "USB2.0-Serial");
    tree.add_linked_port("ttyUSB10", unnamed.slave_path(), "1a86", "", "USB Serial");
    tree.add_linked_port("ttyUSB3", ftdi.slave_path(), "0403", "FTDI", "FT232R USB UART");
    tree.add_linked_port("ttyUSB4", cover.slave_path(), "1a86", "", "USB Serial");
    tree.add_linked_port("ttyUSB5", other_held.slave_path(), "1a86", "", "USB Serial");
    tree.add_linked_port("ttyUSB6", sibling.slave_path(), "1a86", "", "USB Serial");
    std::filesystem::create_symlink(no_descriptor.slave_path(), tree.dev() / "ttyUSB7");
    auto claim = util::SerialPortClaim::acquire(other_held.slave_path(), util::SerialClaimKind::Link, "Other device");
    REQUIRE(claim);
    alpacacore::test::FakeTaskClock clock;
    auto connected = wanderer::create_wandererastro_filterwheel(1, sibling.slave_path(), 19200, clock);
    connected->set_connected(true);
    REQUIRE(connected->get_connected());

    std::atomic<bool> probed_dangling{false};
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Info, [&](alpacacore::logging::LogLevel, std::string_view message) {
            if (message.starts_with("Probing ") && message.find("USB_Serial_gone") != std::string_view::npos) {
                probed_dangling.store(true);
            }
        });
    const auto found = wanderer::enumerate_wanderer_filterwheel_ports(tree.roots());
    CHECK_FALSE(probed_dangling.load());
    REQUIRE(found.size() == 4);
    CHECK(found[3].port_path == unnamed.slave_path());
    CHECK(found[3].device_id.empty());
    CHECK(found[0].port_path == by_id.slave_path());
    CHECK(found[0].device_id == "usb-1a86_USB_Serial-if00-port0");
    CHECK(found[0].model == "WSFW368");
    CHECK(found[0].firmware_version == 20260124);
    CHECK(found[1].port_path == raw.slave_path());
    CHECK(found[1].device_id.empty());
    CHECK(found[1].model == "WSFW508");
    CHECK(found[1].firmware_version == 20260301);
    CHECK(found[2].port_path == sibling.slave_path());
    CHECK(found[2].model.empty());
    CHECK_FALSE(util::is_serial_port_in_use(not_a_tty));
    CHECK(connected->get_connected());
    connected->set_connected(false);
}

// Falsified by: treating a non-hangup read error as the probe's final timeout.
TEST_CASE("WandererAstro FilterWheel scan - a transient read error does not end the probe",
          "[wandererastro][filterwheel][autodetect]") {
    namespace util = alpacacore::util;
    alpacacore::test::FakeUsbSerialTree tree;
    alpacacore::test::FakeSerialStreamer wheel(kSfwFrame, std::chrono::milliseconds(20));
    tree.add_linked_port("ttyUSB0", wheel.slave_path(), "1a86", "", "USB Serial");

    static std::atomic<int> reads{0};
    reads.store(0);
    struct RestoreRead {
        util::TtyReadFn previous;
        ~RestoreRead() { util::tty_read_syscall_for_testing().store(previous); }
    } restore{util::tty_read_syscall_for_testing().exchange([](int fd, void* buffer, std::size_t size) -> ssize_t {
        if (reads.fetch_add(1) < 2) {
            errno = EINVAL;
            return -1;
        }
        return ::read(fd, buffer, size);
    })};

    const auto found = wanderer::enumerate_wanderer_filterwheel_ports(tree.roots());
    REQUIRE(found.size() == 1);
    CHECK(reads.load() > 2);
    CHECK(found[0].port_path == wheel.slave_path());
    CHECK(found[0].model == "WSFW368");
}

// A read the probe counts, whatever it answers: the back-off is a pace, so only a count can see it.
namespace {
std::atomic<int> g_wheel_probe_reads{0};
std::atomic<bool> g_wheel_probe_read_fails{false};
ssize_t counting_probe_read(int fd, void* buffer, std::size_t size) {
    g_wheel_probe_reads.fetch_add(1);
    if (g_wheel_probe_read_fails.load()) {
        errno = EINVAL;
        return -1;
    }
    return ::read(fd, buffer, size);
}
}  // namespace

// Falsified by: wandererastro_filterwheel_protocol_wrapper.cpp probe_port() breaking out on a LinkDead read instead of
// backing off until its deadline.
TEST_CASE("WandererAstro FilterWheel scan - a port that hangs up mid-probe is read until the probe's deadline",
          "[wandererastro][filterwheel][autodetect]") {
    namespace util = alpacacore::util;
    alpacacore::test::FakeUsbSerialTree tree;
    // A token that is no status keeps the probe reading, so the first counted read says it is past open().
    alpacacore::test::FakeSerialStreamer wheel("noise\n", std::chrono::milliseconds(20));
    const std::string port = wheel.slave_path();
    tree.add_linked_port("ttyUSB0", port, "1a86", "", "USB Serial");
    g_wheel_probe_reads.store(0);
    g_wheel_probe_read_fails.store(false);
    struct RestoreRead {
        util::TtyReadFn previous;
        ~RestoreRead() { util::tty_read_syscall_for_testing().store(previous); }
    } restore{util::tty_read_syscall_for_testing().exchange(counting_probe_read)};

    const auto started = std::chrono::steady_clock::now();
    auto scan = std::async(std::launch::async,
                           [&tree] { return wanderer::enumerate_wanderer_filterwheel_ports(tree.roots()); });
    // Not the registry claim: a cut between the claim and open() leaves the probe nothing to read.
    REQUIRE(wait_until([] { return g_wheel_probe_reads.load() > 0; }, std::chrono::seconds(5)));
    wheel.sever_link();
    CHECK(scan.get().empty());
    CHECK(std::chrono::steady_clock::now() - started >= std::chrono::milliseconds(3000));
}

// Falsified by: wandererastro_filterwheel_protocol_wrapper.cpp:223 probe_port() not backing off after a LinkDead read
// (`==` to `!=` on the LinkDead test): the loop spins on the hung-up port until the deadline.
TEST_CASE("WandererAstro FilterWheel scan - a port that hangs up mid-probe is read at a back-off pace, not in a spin",
          "[wandererastro][filterwheel][autodetect]") {
    namespace util = alpacacore::util;
    alpacacore::test::FakeUsbSerialTree tree;
    // A token that is no status keeps the probe reading, so the first counted read says it is past open().
    alpacacore::test::FakeSerialStreamer wheel("noise\n", std::chrono::milliseconds(20));
    const std::string port = wheel.slave_path();
    tree.add_linked_port("ttyUSB0", port, "1a86", "", "USB Serial");
    g_wheel_probe_reads.store(0);
    g_wheel_probe_read_fails.store(false);
    struct RestoreRead {
        util::TtyReadFn previous;
        ~RestoreRead() { util::tty_read_syscall_for_testing().store(previous); }
    } restore{util::tty_read_syscall_for_testing().exchange(counting_probe_read)};

    auto scan = std::async(std::launch::async,
                           [&tree] { return wanderer::enumerate_wanderer_filterwheel_ports(tree.roots()); });
    // Not the registry claim: a cut between the claim and open() leaves the probe nothing to read.
    REQUIRE(wait_until([] { return g_wheel_probe_reads.load() > 0; }, std::chrono::seconds(5)));
    wheel.sever_link();
    CHECK(scan.get().empty());
    // A 50 ms pause per failed read over the 3 s window is about 60 reads; a spin makes tens of thousands.
    CHECK(g_wheel_probe_reads.load() > 5);
    CHECK(g_wheel_probe_reads.load() < 200);
}

// Falsified by: wandererastro_filterwheel_protocol_wrapper.cpp:224 probe_port() not backing off after a read error that
// is not a hangup (`==` to `!=` on the Timeout test, or `!=` to `==` on its err test): the loop spins to the deadline.
TEST_CASE("WandererAstro FilterWheel scan - a read error that persists is retried at a back-off pace, not in a spin",
          "[wandererastro][filterwheel][autodetect]") {
    namespace util = alpacacore::util;
    alpacacore::test::FakeUsbSerialTree tree;
    alpacacore::test::FakeSerialStreamer wheel(kSfwFrame, std::chrono::milliseconds(20));
    tree.add_linked_port("ttyUSB0", wheel.slave_path(), "1a86", "", "USB Serial");
    g_wheel_probe_reads.store(0);
    g_wheel_probe_read_fails.store(true);
    struct RestoreRead {
        util::TtyReadFn previous;
        ~RestoreRead() { util::tty_read_syscall_for_testing().store(previous); }
    } restore{util::tty_read_syscall_for_testing().exchange(counting_probe_read)};

    CHECK(wanderer::enumerate_wanderer_filterwheel_ports(tree.roots()).empty());
    CHECK(g_wheel_probe_reads.load() > 5);
    CHECK(g_wheel_probe_reads.load() < 200);
}

// Falsified by: dropping ttyACM nodes in serial_scan.h or ignoring the requested index in select_port().
TEST_CASE("WandererAstro FilterWheel Driver - auto-detect picks the indexed wheel and names what it found",
          "[wandererastro][filterwheel][autodetect]") {
    alpacacore::test::FakeUsbSerialTree tree;
    auto none = wanderer::create_wandererastro_filterwheel_by_index(0, 0, tree.roots());
    CHECK(alpaca_error_message([&] { none->set_connected(true); }, alpacacore::AlpacaError::NotConnected) ==
          "No Wanderer filter wheel found on any serial port.");

    alpacacore::test::FakeSerialStreamer wheel(kSfwFrame, std::chrono::milliseconds(20));
    tree.add_linked_port("ttyACM12", wheel.slave_path(), "1a86", "", "USB Serial");
    auto second = wanderer::create_wandererastro_filterwheel_by_index(0, 1, tree.roots());
    CHECK(alpaca_error_message([&] { second->set_connected(true); }, alpacacore::AlpacaError::NotConnected) ==
          "Filter wheel index 1 out of range (detected 1)");
    auto first = wanderer::create_wandererastro_filterwheel_by_index(0, 0, tree.roots());
    first->set_connected(true);
    CHECK(first->get_connected());
    CHECK(first->get_position() == 2);
    first->set_connected(false);
}

// Falsified by: the token parser retaining the oversized token when it reaches the clear boundary.
TEST_CASE("WandererAstro FilterWheel Protocol Wrapper - an oversized token is discarded before the next model",
          "[wandererastro][filterwheel][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer wheel(std::string(65, 'B') + kSfwFrame, std::chrono::milliseconds(20));
    wanderer::WandererFilterWheelProtocolWrapper wrapper(clock);
    REQUIRE(wrapper.connect(wheel_config(wheel.slave_path(), 1)) == "WSFW368");
    CHECK(wrapper.get_status().position == 3);
    wrapper.disconnect();
}

// Falsified by: wandererastro_filterwheel_protocol_wrapper.cpp TokenStreamParser accepting a position above
// kFilterWheelSlotCount.
TEST_CASE("WandererAstro FilterWheel Protocol Wrapper - a stream with no well-formed frame publishes no status",
          "[wandererastro][filterwheel][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    wanderer::WandererFilterWheelProtocolWrapper wrapper(clock);
    // A token before any model token, an implausible slot, a malformed firmware and a runaway token, each followed
    // by fields that must not be taken as that frame's.
    const std::string garbage =
        "XYZAWSFW368A20260124A9ABCDEFGHIA1AWSFW368AfwA3ABCDEFGHIA1A" + std::string(70, 'B') + "A3ABCDEFGHIA1A\n";
    alpacacore::test::FakeSerialStreamer wheel(garbage, std::chrono::milliseconds(20));
    CHECK(alpaca_error_message([&] { wrapper.connect(wheel_config(wheel.slave_path(), 1)); },
                               alpacacore::AlpacaError::NotConnected) ==
          "No Wanderer filter wheel status detected on " + wheel.slave_path());
    CHECK_FALSE(wrapper.get_status().valid);
    CHECK_FALSE(wrapper.is_connected());

    wheel.set_frame(garbage + kSfwFrame);  // the next model token resynchronises
    CHECK(wrapper.connect(wheel_config(wheel.slave_path())) == "WSFW368");
    CHECK(wrapper.get_status().position == 3);
    wrapper.disconnect();
}

// Falsified by: wandererastro_filterwheel_protocol_wrapper.cpp connect() taking any firmware as supported.
TEST_CASE("WandererAstro FilterWheel Protocol Wrapper - firmware below the floor refuses the connect",
          "[wandererastro][filterwheel][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    wanderer::WandererFilterWheelProtocolWrapper wrapper(clock);
    alpacacore::test::FakeSerialStreamer wheel("WSFW368A20250101A3ABCDEFGHIA0A0A0A0A0A0A0A0A1A\n",
                                               std::chrono::milliseconds(20));
    CHECK(alpaca_error_message([&] { wrapper.connect(wheel_config(wheel.slave_path())); },
                               alpacacore::AlpacaError::NotConnected) ==
          "Wanderer filter wheel firmware 20250101 is too old (minimum 20260124); update it with the vendor's "
          "WandererEmpire application");
    CHECK_FALSE(wrapper.is_connected());
    CHECK_FALSE(wrapper.get_status().valid);  // the frame it read is dropped with the session
    CHECK_FALSE(wrapper.get_firmware_date().has_value());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(wheel.slave_path()));
}

// Falsified by: wandererastro_stream_session.cpp lose_link_locked() not clearing the cache (the frame is complete
// before the hangup, so the session publishes and its reader loses the link). Red on main for the cover: its
// failed Connect kept the frame and the firmware date.
TEST_CASE(
    "WandererAstro FilterWheel Protocol Wrapper - a hangup after the first frame of a Connect leaves no status "
    "behind",
    "[wandererastro][filterwheel][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer wheel(kSfwFrame, std::chrono::milliseconds(20));
    const std::string port = wheel.slave_path();
    wanderer::WandererFilterWheelProtocolWrapper wrapper(clock);
    std::string seen;
    std::atomic<bool> cut{false};
    // On the 'A' that ends the first whole frame's slot, before the wrapper parses it: pull the cable.
    wrapper.set_byte_hook_for_testing([&](char ch) {
        if (cut.load()) return;
        if (ch == 'A' && seen.ends_with("WSFW368A20260124A3")) {
            wheel.sever_link();
            cut.store(true);
        }
        seen += ch;
    });
    // A wrapper that publishes on that frame loses the link from its reader: wait for that before Connect returns.
    std::atomic<bool> lost{false};
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Info, [&](alpacacore::logging::LogLevel, std::string_view message) {
            if (!message.starts_with("Connected to WSFW368")) return;
            lost.store(wait_until([&] { return !wrapper.link_alive(); }, std::chrono::seconds(5)));
        });
    int code = 0;
    try {
        wrapper.connect(wheel_config(port));
    } catch (const alpacacore::AlpacaException& error) {
        code = error.error_code();
    }
    CHECK((code == 0 ? lost.load() : code == alpacacore::AlpacaError::NotConnected));
    CHECK(cut.load());
    CHECK_FALSE((wrapper.is_connected() && wrapper.link_alive()));
    if (code != 0) CHECK_FALSE(wrapper.link_fault().has_value());  // a session that never started is not lost
    CHECK_FALSE(wrapper.get_status().valid);
    CHECK_FALSE(wrapper.get_firmware_date().has_value());
    wrapper.disconnect();
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(port));
}

// Falsified by: wandererastro_filterwheel_protocol_wrapper.cpp:347 the handshake ready lambda returning true on
// firmware zero.
TEST_CASE("WandererAstro FilterWheel Protocol Wrapper - firmware zero does not mask the first valid date",
          "[wandererastro][filterwheel][unit][fake]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeTaskClock clock;
    std::atomic<bool> saw_zero_frame{false};
    wanderer::WandererFilterWheelProtocolWrapper wrapper(clock);
    wrapper.set_byte_hook_for_testing([&](char byte) {
        if (byte != '\n') return;
        const auto status = wrapper.get_status();
        if (status.valid && status.firmware_version == 0) saw_zero_frame.store(true);
    });

    // The handshake is not ready on firmware zero, so Connect waits for the second snapshot and succeeds.
    alpacacore::test::FakeSerialStreamer wheel("WSFW368A0A3A\nWSFW368A20261231A3A\n", 1s, 25ms);
    REQUIRE(wrapper.connect(wheel_config(wheel.slave_path())) == "WSFW368");
    CHECK(saw_zero_frame.load());
    CHECK(wrapper.get_firmware_date() == "2026-12-31");
    wrapper.disconnect();
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_filterwheel_protocol_wrapper.cpp:258 starting
// `seeded` true, and :266 making the std::exchange(seeded, false) test read true, so a frame with firmware 0 and no
// scan seed is not counted as seen.
TEST_CASE("WandererAstro FilterWheel Protocol Wrapper - a lone frame with firmware zero is old firmware",
          "[wandererastro][filterwheel][unit][fake]") {
    // One frame inside the 1 s Connect: the next is due at 2.1 s.
    alpacacore::test::FakeSerialStreamer wheel("WSFW368A0A3A\n", std::chrono::seconds(2),
                                               std::chrono::milliseconds(100));
    wanderer::WandererFilterWheelProtocolWrapper wrapper;
    CHECK(alpaca_error_message([&] { wrapper.connect(wheel_config(wheel.slave_path(), 1)); },
                               alpacacore::AlpacaError::NotConnected) ==
          "Wanderer filter wheel firmware 0 is too old (minimum 20260124); update it with the vendor's "
          "WandererEmpire application");
}

// A stale scan frame lands nothing, so the first frame read on the port is still the first frame seen there.
// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_filterwheel_protocol_wrapper.cpp:261 storing true in
// `seeded` whatever scan() returns, so the stale seed hides the port's own undated frame and the Connect reports no
// status instead of the firmware.
TEST_CASE("WandererAstro FilterWheel Protocol Wrapper - after a stale scan frame a lone undated frame is old firmware",
          "[wandererastro][filterwheel][unit][fake][autodetect]") {
    // One frame inside the 1 s Connect: the next is due at 2.1 s.
    alpacacore::test::FakeSerialStreamer wheel("WSFW368A0A3A\n", std::chrono::seconds(2),
                                               std::chrono::milliseconds(100));
    wanderer::WandererFilterWheelProtocolWrapper wrapper;
    auto config = wheel_config(wheel.slave_path(), 1);
    wanderer::FilterWheelStatus dated;
    dated.valid = true;
    dated.model = "WSFW368";
    dated.firmware_version = 20260124;
    dated.position = 3;
    config.scan_frame = dated;
    config.scan_frame_at = std::chrono::steady_clock::now() - std::chrono::seconds(10);  // past the 3.5 s bound
    CHECK(alpaca_error_message([&] { wrapper.connect(config); }, alpacacore::AlpacaError::NotConnected) ==
          "Wanderer filter wheel firmware 0 is too old (minimum 20260124); update it with the vendor's "
          "WandererEmpire application");
    CHECK_FALSE(wrapper.is_connected());
}

// Falsified by: AlpacaCore/src/vendors/wandererastro/wandererastro_filterwheel_protocol_wrapper.cpp:261 making the seed
// function return true for a stale scan frame, so the previous session's last frame lands as this Connect's status.
TEST_CASE("WandererAstro FilterWheel Protocol Wrapper - a stale scan frame does not revive the last session's status",
          "[wandererastro][filterwheel][unit][fake][autodetect]") {
    alpacacore::test::FakeSerialStreamer live(kSfw50Frame, std::chrono::milliseconds(20));
    alpacacore::test::FakeSerialStreamer silent(kSfw50Frame, std::chrono::milliseconds(300), std::chrono::seconds(60));
    wanderer::WandererFilterWheelProtocolWrapper wrapper;
    REQUIRE(wrapper.connect(wheel_config(live.slave_path())) == "WSFW508");
    wrapper.disconnect();

    auto config = wheel_config(silent.slave_path(), 1);
    config.scan_frame = wanderer::FilterWheelStatus{};
    config.scan_frame_at = std::chrono::steady_clock::now() - std::chrono::seconds(10);  // past the 3.5 s bound
    CHECK(alpaca_error_message([&] { wrapper.connect(config); }, alpacacore::AlpacaError::NotConnected) ==
          "No Wanderer filter wheel status detected on " + silent.slave_path());
}

// Falsified by: wandererastro_stream_session.cpp handshake() returning Ready on a landed seed without asking ready(),
// so a scan frame with no firmware date fails the firmware floor instead of waiting for the wheel's dated frame.
TEST_CASE("WandererAstro FilterWheel Protocol Wrapper - a scan frame with no firmware date waits for a dated one",
          "[wandererastro][filterwheel][unit][fake][autodetect]") {
    alpacacore::test::FakeSerialStreamer wheel("WSFW368A20260124A5ABCDEFGHIA0A0A0A0A0A0A0A0A1A\n",
                                               std::chrono::milliseconds(20));
    wanderer::WandererFilterWheelProtocolWrapper wrapper;
    auto config = wheel_config(wheel.slave_path());
    wanderer::FilterWheelStatus undated;  // slot 7, firmware 0
    undated.valid = true;
    undated.model = "WSFW368";
    undated.position = 7;
    config.scan_frame = undated;
    config.scan_frame_at = std::chrono::steady_clock::now();
    REQUIRE(wrapper.connect(config) == "WSFW368");
    CHECK(wrapper.get_firmware_date() == "2026-01-24");
    CHECK(wrapper.get_status().position == 5);
    wrapper.disconnect();
}

// Falsified by: wandererastro_filterwheel_protocol_wrapper.cpp connect() counting the scan's frame as a frame seen on
// the port, so a silent port after an undated scan frame is refused as old firmware instead of as no status.
TEST_CASE("WandererAstro FilterWheel Protocol Wrapper - a silent port after an undated scan frame is no status",
          "[wandererastro][filterwheel][unit][fake][autodetect]") {
    alpacacore::test::FakeSerialStreamer silent("WSFW368A20260124A5A\n", std::chrono::milliseconds(300),
                                                std::chrono::seconds(60));
    wanderer::WandererFilterWheelProtocolWrapper wrapper;
    auto config = wheel_config(silent.slave_path(), 1);
    wanderer::FilterWheelStatus undated;
    undated.valid = true;
    undated.model = "WSFW368";
    undated.position = 7;
    config.scan_frame = undated;
    config.scan_frame_at = std::chrono::steady_clock::now();
    CHECK(alpaca_error_message([&] { wrapper.connect(config); }, alpacacore::AlpacaError::NotConnected) ==
          "No Wanderer filter wheel status detected on " + silent.slave_path());
}

// Falsified by: wandererastro_filterwheel_protocol_wrapper.cpp connect() not counting a dated scan frame as seen, so
// an auto-detected wheel on old firmware is refused as no status instead of told to update.
TEST_CASE("WandererAstro FilterWheel Protocol Wrapper - an auto-detected wheel on old firmware is told to update",
          "[wandererastro][filterwheel][unit][fake][autodetect]") {
    alpacacore::test::FakeSerialStreamer silent("WSFW368A20250101A3A\n", std::chrono::milliseconds(300),
                                                std::chrono::seconds(60));
    wanderer::WandererFilterWheelProtocolWrapper wrapper;
    auto config = wheel_config(silent.slave_path(), 1);
    wanderer::FilterWheelStatus old_firmware;
    old_firmware.valid = true;
    old_firmware.model = "WSFW368";
    old_firmware.firmware_version = 20250101;
    old_firmware.position = 3;
    config.scan_frame = old_firmware;
    config.scan_frame_at = std::chrono::steady_clock::now();
    CHECK(alpaca_error_message([&] { wrapper.connect(config); }, alpacacore::AlpacaError::NotConnected) ==
          "Wanderer filter wheel firmware 20250101 is too old (minimum 20260124); update it with the vendor's "
          "WandererEmpire application");
    CHECK_FALSE(wrapper.is_connected());
}

// Falsified by: wandererastro_filterwheel_protocol_wrapper.cpp land() formatting an implausible firmware date as
// YYYY-MM-DD.
TEST_CASE("WandererAstro FilterWheel Protocol Wrapper - a second connect is refused and the firmware date is read",
          "[wandererastro][filterwheel][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    wanderer::WandererFilterWheelProtocolWrapper wrapper(clock);
    alpacacore::test::FakeSerialStreamer wheel("WSFW368A20261231A3ABCDEFGHIA0A0A0A0A0A0A0A0A1A\n",
                                               std::chrono::milliseconds(20));
    wrapper.connect(wheel_config(wheel.slave_path()));
    CHECK(wrapper.get_firmware_date() == "2026-12-31");
    require_alpaca_error([&] { wrapper.connect(wheel_config(wheel.slave_path())); },
                         alpacacore::AlpacaError::InvalidOperation);
    CHECK(wrapper.is_connected());
    wrapper.disconnect();

    alpacacore::test::FakeSerialStreamer odd("WSFW368A20261399A3ABCDEFGHIA0A0A0A0A0A0A0A0A1A\n",
                                             std::chrono::milliseconds(20));
    wrapper.connect(wheel_config(odd.slave_path()));
    CHECK(wrapper.get_firmware_date() == "20261399");
    wrapper.disconnect();
}

// Falsified by: wandererastro_filterwheel_protocol_wrapper.cpp merge_optional_fields dropping letters from partial
// frames.
TEST_CASE("WandererAstro FilterWheel Protocol Wrapper - moving frames retain trailing fields",
          "[wandererastro][filterwheel][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer wheel("WSFW368\r\n20260201A1ABCDEFGHIA0A0A0A0A0A0A0A0A7A\n",
                                               std::chrono::milliseconds(20));
    wanderer::WandererFilterWheelProtocolWrapper wrapper(clock);
    REQUIRE(wrapper.connect(wheel_config(wheel.slave_path())) == "WSFW368");
    REQUIRE(wait_until([&] { return wrapper.get_status().device_id == 7; }, std::chrono::seconds(5)));
    CHECK(wrapper.get_status().position == 1);
    CHECK(wrapper.get_status().letters == "BCDEFGHI");
    CHECK(wrapper.get_firmware_date() == "2026-02-01");

    wheel.set_frame("WSFW368A20261231A8A\n");
    REQUIRE(wait_until([&] { return wrapper.get_status().position == 8; }, std::chrono::seconds(5)));
    const auto status = wrapper.get_status();
    CHECK(status.letters == "BCDEFGHI");
    CHECK(status.device_id == 7);
    CHECK(status.firmware_version == 20261231);
    CHECK(wrapper.get_firmware_date() == "2026-02-01");
    wrapper.disconnect();
}

// Falsified by: wandererastro_filterwheel_protocol_wrapper.cpp TokenStreamParser allowing a 65th token byte.
TEST_CASE("WandererAstro FilterWheel Protocol Wrapper - keeps a full token but discards overflow",
          "[wandererastro][filterwheel][unit][fake]") {
    const auto token_size = GENERATE(64, 65);
    const std::string letters(token_size, 'B');
    alpacacore::test::FakeTaskClock clock;
    const std::string frame = "WSFW368A20260124A3A" + letters + "A0A0A0A0A0A0A0A0A7A\n";
    // A distinct trailing frame proves the reader processed the earlier overflow or complete token.
    alpacacore::test::FakeSerialStreamer wheel(frame + "WSFW368A20260124A4A\n", std::chrono::milliseconds(20));
    wanderer::WandererFilterWheelProtocolWrapper wrapper(clock);
    REQUIRE(wrapper.connect(wheel_config(wheel.slave_path())) == "WSFW368");
    REQUIRE(wait_until([&] { return wrapper.get_status().position == 4; }, std::chrono::seconds(5)));
    const auto status = wrapper.get_status();
    CHECK(status.letters == (token_size == 64 ? letters : ""));
    CHECK(status.device_id == (token_size == 64 ? 7 : 0));
    wrapper.disconnect();
}

// Falsified by: the reader treating its no-data timeout as a byte and prefixing the model token with NUL.
TEST_CASE("WandererAstro FilterWheel Protocol Wrapper - a read timeout leaves the next model token intact",
          "[wandererastro][filterwheel][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::PtyPair pty("Wanderer filter wheel after timeout");
    wanderer::WandererFilterWheelProtocolWrapper wrapper(clock);
    auto connecting =
        std::async(std::launch::async, [&] { return wrapper.connect(wheel_config(pty.slave_path(), 3)); });
    // The first clock read resets link health; the second is the empty reader pass. Send exactly one complete frame.
    REQUIRE(clock.wait_for_now_calls(2, std::chrono::seconds(5)));
    const std::string frame(kSfwFrame);
    const std::atomic<bool> stop{false};
    REQUIRE(alpacacore::test::pty_write_bounded(pty.master_fd(), frame, stop) == frame.size());
    CHECK(connecting.get() == "WSFW368");
    CHECK(wrapper.get_status().position == 3);
}

// Falsified by: wandererastro_stream_session.cpp handshake() leaving old status bytes queued.
TEST_CASE("WandererAstro FilterWheel Protocol Wrapper - Connect identifies the current wheel",
          "[wandererastro][filterwheel][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer wheel("WSFW508A20260301A5ABCDEFGHIA0A0A0A0A0A0A0A0A1A\n",
                                               std::chrono::milliseconds(20));
    REQUIRE(alpacacore::test::wanderer::stage_stale_frame(wheel, kSfwFrame));
    wanderer::WandererFilterWheelProtocolWrapper wrapper(clock);
    CHECK(wrapper.connect(wheel_config(wheel.slave_path())) == "WSFW368");
    CHECK(wrapper.get_firmware_date() == "2026-01-24");
    CHECK(wrapper.get_status().position == 3);
    wrapper.disconnect();
}

// Falsified by: the protocol wrapper destructor omitting the disconnect that joins its reader.
TEST_CASE("WandererAstro FilterWheel Protocol Wrapper - destroying a connected wrapper releases the port",
          "[wandererastro][filterwheel][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer wheel(kSfwFrame, std::chrono::milliseconds(20));
    const auto port = wheel.slave_path();
    {
        wanderer::WandererFilterWheelProtocolWrapper wrapper(clock);
        REQUIRE(wrapper.connect(wheel_config(port)) == "WSFW368");
        CHECK(alpacacore::util::is_serial_port_in_use(port));
    }
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(port));
}

// Falsified by: wandererastro_filterwheel_driver.cpp set_position's catch not restoring moving_, so Position reports a
// move that never started.
TEST_CASE("WandererAstro FilterWheel Driver - a write or read that fails on a live port changes nothing it reports",
          "[wandererastro][filterwheel][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer wheel(kSfwFrame, std::chrono::milliseconds(300));
    const std::string port = wheel.slave_path();
    const auto before = alpacacore::test::fds_open_on(port);
    auto driver = wanderer::create_wandererastro_filterwheel(0, port, 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_position() == 2);
    const int fd = wheel_fd(port, before);
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::replace_fd_with_eventfd(fd));

    // The cached slot is already the requested slot. A wire write here would fail on the eventfd.
    CHECK_NOTHROW(driver->set_position(2));

    CHECK(alpaca_error_message([&] { driver->set_position(5); }, alpacacore::AlpacaError::DriverException) ==
          "Serial write failed: " + alpacacore::util::errno_string(EINVAL));
    CHECK(driver->get_position() == 2);  // not -1: no move was started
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

// Falsified by: restoring a different target slot when a new command write fails.
TEST_CASE("WandererAstro FilterWheel Driver - a failed command preserves the previous move target",
          "[wandererastro][filterwheel][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer wheel(kSfwFrame, std::chrono::milliseconds(20));
    const auto port = wheel.slave_path();
    const auto before = alpacacore::test::fds_open_on(port);
    auto driver = wanderer::create_wandererastro_filterwheel(0, port, 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_position() == 2);

    driver->set_position(5);
    REQUIRE(wait_until_sfw([&] { return wheel.received("2006"); }, std::chrono::seconds(5)));
    REQUIRE(driver->get_position() == -1);

    std::string arrived = kSfwFrame;
    const auto position = arrived.find("A3A");
    REQUIRE(position != std::string::npos);
    arrived[position + 1] = '6';
    wheel.set_frame(arrived);
    REQUIRE(alpacacore::test::wanderer::wait_for_frames(wheel, 2));
    wheel.set_muted(true);
    REQUIRE(drain_after_mute(wheel, clock));

    // The reader has seen slot 6, but no Position read has cleared the move latch.
    const int fd = wheel_fd(port, before);
    REQUIRE(fd >= 0);
    REQUIRE(alpacacore::test::replace_fd_with_eventfd(fd));
    require_alpaca_error([&] { driver->set_position(1); }, alpacacore::AlpacaError::DriverException);
    CHECK(driver->get_position() == 5);
    driver->set_connected(false);
}

// #3371: the link faults after a move passed its link check. The last slot is then no longer known, so the move goes to
// the wheel even when it names that slot.
// Falsified by: wandererastro_filterwheel_driver.cpp set_position() dropping `s.valid &&` (the move is taken as already
// done on a slot nobody has read since the fault).
TEST_CASE("WandererAstro FilterWheel Driver - a move to the last known slot is sent when the link faults under it",
          "[wandererastro][filterwheel][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer wheel(kSfwFrame, std::chrono::milliseconds(20));
    auto driver = wanderer::create_wandererastro_filterwheel(0, wheel.slave_path(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_position() == 2);
    wheel.set_muted(true);
    REQUIRE(drain_after_mute(wheel, clock));
    bool faulted = false;
    wanderer::seams_for_testing(*driver).move_link_checked.set([&] {
        faulted = advance_one_pass(clock, std::chrono::milliseconds(10001)) && !driver->get_link_fault().empty();
    });
    REQUIRE_NOTHROW(driver->set_position(2));
    wanderer::seams_for_testing(*driver).move_link_checked.set({});
    REQUIRE(faulted);
    CHECK(wait_until_sfw([&] { return wheel.received("2003"); }, std::chrono::seconds(5)));
    driver->set_connected(false);
}

// Falsified by: wandererastro_stream_session.cpp read_pass not re-checking link_lost_ before a field lands,
// so the position read across a write's loss refills the cleared cache.
TEST_CASE("WandererAstro FilterWheel Protocol Wrapper - a slot read across a write's loss leaves the cache cleared",
          "[wandererastro][filterwheel][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer wheel(kSfwFrame, std::chrono::milliseconds(20));
    const std::string port = wheel.slave_path();
    const auto before = alpacacore::test::fds_open_on(port);
    wanderer::WandererFilterWheelProtocolWrapper wrapper(clock);
    std::atomic<int> fd{-1};
    std::atomic<bool> armed{false};
    std::atomic<int> write_code{0};
    std::atomic<bool> fired{false};
    char previous = 0;  // reader thread only
    // On the 'A' that ends the slot field ("3A"): the fd keeps reading but no longer writes, and a command meets
    // that as a loss. Without the re-check that byte would publish slot 3 again.
    wrapper.set_byte_hook_for_testing([&](char ch) {
        const bool slot_end = previous == '3' && ch == 'A';
        previous = ch;
        if (!slot_end || !armed.exchange(false)) return;
        alpacacore::test::replace_fd_on_tty(fd.load(), port, O_RDONLY);
        write_code.store(alpacacore::test::worker_code_of([&] { wrapper.select_filter(4); }));
        fired.store(true);
    });
    wrapper.connect(wheel_config(port));
    fd.store(wheel_fd(port, before));
    REQUIRE(fd.load() >= 0);
    armed.store(true);

    REQUIRE(wait_until([&] { return fired.load(); }, std::chrono::seconds(5)));
    CHECK(write_code.load() == alpacacore::AlpacaError::NotConnected);
    REQUIRE(wait_until([&] { return !alpacacore::util::is_serial_port_in_use(port); }, std::chrono::seconds(5)));
    CHECK_FALSE(wrapper.link_alive());
    CHECK_FALSE(wrapper.get_status().valid);
    CHECK(wrapper.link_fault() == "Serial link lost (errno 9)");
    CHECK(alpaca_error_message([&] { wrapper.select_filter(4); }, alpacacore::AlpacaError::NotConnected) ==
          "Wanderer filter wheel link lost; Connect again once the wheel is back");
    wrapper.disconnect();
    CHECK(wrapper.link_alive());
}

// Falsified by: wandererastro_stream_session.cpp end_link_from_reader not returning when a write
// already latched the loss, so the stale fault's reason replaces the write's.
TEST_CASE(
    "WandererAstro FilterWheel Protocol Wrapper - a write's loss keeps its reason when the fault goes stale after it",
    "[wandererastro][filterwheel][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeSerialStreamer wheel(kSfwFrame, std::chrono::milliseconds(20));
    const std::string port = wheel.slave_path();
    const auto before = alpacacore::test::fds_open_on(port);
    wanderer::WandererFilterWheelProtocolWrapper wrapper(clock);
    std::atomic<int> fd{-1};
    std::atomic<bool> armed{false};
    std::atomic<bool> fired{false};
    wrapper.set_byte_hook_for_testing([&](char) {
        if (!armed.exchange(false)) return;
        alpacacore::test::replace_fd_on_tty(fd.load(), port, O_RDONLY);
        (void)alpacacore::test::worker_code_of([&] { wrapper.select_filter(4); });
        clock.advance(alpacacore::util::kLinkStalenessBound);
        fired.store(true);
    });
    wrapper.connect(wheel_config(port));
    fd.store(wheel_fd(port, before));
    REQUIRE(fd.load() >= 0);
    REQUIRE(wrapper.get_status().valid);
    wheel.set_muted(true);
    REQUIRE(alpacacore::test::wanderer::drain_after_mute(wheel, clock));
    REQUIRE(alpacacore::test::wanderer::advance_one_pass(clock, std::chrono::milliseconds(10001)));
    REQUIRE(wrapper.link_fault().has_value());
    CHECK_FALSE(wrapper.get_status().valid);
    armed.store(true);
    wheel.set_muted(false);

    REQUIRE(wait_until([&] { return fired.load(); }, std::chrono::seconds(5)));
    REQUIRE(wait_until([&] { return !alpacacore::util::is_serial_port_in_use(port); }, std::chrono::seconds(5)));
    CHECK_FALSE(wrapper.link_alive());
    CHECK(wrapper.link_fault() == "Serial link lost (errno 9)");
    wrapper.disconnect();
    CHECK_FALSE(wrapper.link_fault().has_value());
}

// Falsified by: wandererastro_filterwheel_driver.cpp accepting a move before Connected is published.
TEST_CASE("WandererAstro FilterWheel Driver - moves wait for a published connection",
          "[wandererastro][filterwheel][unit][fake]") {
    alpacacore::test::FakeSerialStreamer wheel(kSfwFrame, std::chrono::milliseconds(20));
    alpacacore::test::Latch established;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Info,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message.starts_with("Connected to WSFW368 filter wheel"))
                                               established.block();
                                       });
    auto driver = wanderer::create_wandererastro_filterwheel(0, wheel.slave_path());
    driver->connect();
    REQUIRE(established.wait_entered());

    CHECK_FALSE(driver->get_connected());
    require_alpaca_error([&] { driver->set_position(4); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE(wheel.wait_for_quiet(std::chrono::seconds(5)));
    CHECK(wheel.commands().empty());

    established.release();
    CHECK(wait_until([&] { return driver->get_connected(); }, std::chrono::seconds(5)));
    driver->set_connected(false);
}

// Falsified by: wandererastro_filterwheel_driver.cpp set_connected not checking protocol_.link_alive() after the
// wrapper connect, so the calibrate fails it with the wrapper's own words instead.
TEST_CASE("WandererAstro FilterWheel Driver - a link lost between the wrapper connect and the publish fails it",
          "[wandererastro][filterwheel][unit][fake][link-lost]") {
    alpacacore::test::FakeSerialStreamer wheel(kSfwFrame, std::chrono::milliseconds(20));
    const std::string port = wheel.slave_path();
    auto driver = wanderer::create_wandererastro_filterwheel(0, port);
    std::atomic<bool> cut{false};
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Info, [&](alpacacore::logging::LogLevel, std::string_view message) {
            if (message.rfind("Connected to WSFW368 filter wheel", 0) != 0) return;
            wheel.sever_link();
            cut.store(wait_until([&] { return !driver->get_link_fault().empty(); }, std::chrono::seconds(5)));
        });
    CHECK(alpaca_error_message([&] { driver->set_connected(true); }, alpacacore::AlpacaError::NotConnected) ==
          "Wanderer filter wheel link lost during connect");
    CHECK(cut.load());
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(port));
}

// Falsified by: wandererastro_filterwheel_driver.cpp set_connected's calibrate catch not disconnecting the wrapper,
// so the port stays held by a driver that reports disconnected.
TEST_CASE("WandererAstro FilterWheel Driver - a homing command that fails on a live port fails the connect",
          "[wandererastro][filterwheel][unit][fake]") {
    alpacacore::test::FakeSerialStreamer wheel(kSfwFrame, std::chrono::milliseconds(20));
    const std::string port = wheel.slave_path();
    const auto before = alpacacore::test::fds_open_on(port);
    auto driver = wanderer::create_wandererastro_filterwheel(0, port);
    std::atomic<bool> swapped{false};
    // Between the wrapper connect and the calibrate: the homing write meets an eventfd whose count is full, so the
    // 8-byte "1500002\r" waits for room until the write deadline (ETIMEDOUT, no loss).
    alpacacore::test::CaseLogSink sink(
        alpacacore::logging::LogLevel::Info, [&](alpacacore::logging::LogLevel, std::string_view message) {
            if (message.rfind("Connected to WSFW368 filter wheel", 0) != 0) return;
            const int fd = wheel_fd(port, before);
            const std::uint64_t full = 0xfffffffffffffffeULL;
            swapped.store(fd >= 0 && alpacacore::test::replace_fd_with_eventfd(fd) &&
                          ::write(fd, &full, sizeof(full)) == static_cast<ssize_t>(sizeof(full)));
        });
    CHECK(alpaca_error_message([&] { driver->set_connected(true); }, alpacacore::AlpacaError::DriverException) ==
          "Serial write failed: " + alpacacore::util::errno_string(ETIMEDOUT));
    CHECK(swapped.load());
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(port));
    CHECK_FALSE(wheel.received("1500002"));
}

// Falsified by: wandererastro_filterwheel_driver.cpp set_connected not returning when the connect task consumes a
// pending disconnect.
TEST_CASE("WandererAstro FilterWheel Driver - a Disconnect recorded before the connect task runs keeps it down",
          "[wandererastro][filterwheel][unit][fake]") {
    alpacacore::test::FakeSerialStreamer wheel(kSfwFrame, std::chrono::milliseconds(20));
    auto driver = wanderer::create_wandererastro_filterwheel(0, wheel.slave_path());
    const bool already_connected = GENERATE(false, true);
    CAPTURE(already_connected);
    if (already_connected) {
        driver->set_connected(true);
        REQUIRE(driver->get_connected());
    }
    REQUIRE(wheel.wait_for_quiet(std::chrono::seconds(5)));
    const auto commands_before_reconnect = wheel.commands();
    alpacacore::test::Latch held;
    alpacacore::test::CaseLogSink sink(alpacacore::logging::LogLevel::Trace,
                                       [&](alpacacore::logging::LogLevel, std::string_view message) {
                                           if (message == "run_connection_task: entry connect=true") held.block();
                                       });
    driver->connect();
    REQUIRE(held.wait_entered());
    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(wheel.slave_path()));
    held.release();
    CHECK(wait_until([&] { return !driver->get_connecting(); }, std::chrono::seconds(5)));
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(alpacacore::util::is_serial_port_in_use(wheel.slave_path()));
    CHECK(wheel.commands() == commands_before_reconnect);
}

// Falsified by: wandererastro_stream_session.cpp lose_link_locked delete the link_lost_at_.note(clock_.now()) call (no
// stamp at the loss); wandererastro_stream_session.cpp handshake delete the link_lost_at_.consume() call (the relink
// keeps the stamp).
TEST_CASE(
    "WandererAstro FilterWheel Driver - a lost link is stamped once on the task clock and the next Connect clears it",
    "[wandererastro][filterwheel][unit][fake][link-lost]") {
    alpacacore::test::FakeTaskClock clock;  // outlives the driver
    alpacacore::test::FakeSerialStreamer wheel(kSfwFrame, std::chrono::milliseconds(300));
    alpacacore::test::FakeSerialStreamer replugged(kReplugSfwFrame, std::chrono::milliseconds(300));
    alpacacore::test::FakeSerialStreamer replugged_again(kReplugSfwFrame, std::chrono::milliseconds(300));
    alpacacore::test::ReplugPort port(wheel);
    auto driver =
        alpacacore::vendor::wandererastro::create_wandererastro_filterwheel(0, port.path.string(), 19200, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK_FALSE(alpacacore::vendor::wandererastro::consume_link_lost_at_for_testing(*driver).has_value());

    const auto lost_at = clock.now();
    wheel.sever_link();
    REQUIRE(wait_until_sfw([&] { return !driver->get_connected(); }, std::chrono::milliseconds(2000)));
    clock.advance(std::chrono::minutes(5));
    require_alpaca_error([&]() { driver->get_position(); }, alpacacore::AlpacaError::NotConnected);  // a second failure
    CHECK(alpacacore::vendor::wandererastro::consume_link_lost_at_for_testing(*driver) == lost_at);

    // A loss that stands unconsumed is cleared by the relink's Connect.
    port.replug(replugged);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    replugged.sever_link();
    REQUIRE(wait_until_sfw([&] { return !driver->get_connected(); }, std::chrono::milliseconds(2000)));
    port.replug(replugged_again);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK_FALSE(alpacacore::vendor::wandererastro::consume_link_lost_at_for_testing(*driver).has_value());
    driver->set_connected(false);
}

// A stream that never goes quiet: terminated tokens, none a valid status, and the writer keeps the line full, so the
// reader never finds it empty. The probe must still end at its 3 s deadline.
TEST_CASE("WandererAstro FilterWheel scan - a token stream that never goes quiet ends the probe at its deadline",
          "[wandererastro][filterwheel][autodetect]") {
    using namespace std::chrono_literals;
    alpacacore::test::FakeUsbSerialTree tree;
    std::string flood;
    while (flood.size() < 256 * 1024) flood += "xA";
    alpacacore::test::FakeSerialStreamer wheel(flood, 0ms);
    tree.add_linked_port("ttyUSB0", wheel.slave_path(), "1a86", "", "USB Serial");

    auto scan = std::async(std::launch::async,
                           [&tree] { return wanderer::enumerate_wanderer_filterwheel_ports(tree.roots()); });
    const bool ended = scan.wait_for(20s) == std::future_status::ready;
    if (!ended) wheel.sever_link();  // unblock the hung probe so the case can fail instead of hanging
    CHECK(ended);
    CHECK(scan.get().empty());
}
