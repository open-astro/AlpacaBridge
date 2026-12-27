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
#include <alpacacore/vendor/zwo/zwo_filterwheel_driver.h>
#include <alpacacore/version.h>
#ifdef ALPACACORE_ENABLE_IOPTRON
#include <alpacacore/vendor/ioptron/ioptron_filterwheel_driver.h>
#endif

#include <atomic>
#include <chrono>
#include <functional>
#include <optional>
#include <string>
#include <thread>
#include <typeinfo>
#include <variant>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_task_clock.h"
#include "fake_zwo_efw_sdk.h"
#include "getter_stall_probe.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::alpaca_error_message;
using alpacacore::test::require_alpaca_error;

} // namespace

TEST_CASE("ZWO EFW Filter Wheel Driver - Defaults", "[zwo][filterwheel][unit]") {
    auto driver = alpacacore::vendor::zwo::create_zwo_efw_filterwheel_by_index(0, 0);

    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::FilterWheel);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    CHECK(driver->get_name() == "ZWO EFW");
}

TEST_CASE("ZWO EFW Filter Wheel Driver - Disconnected Behavior", "[zwo][filterwheel][unit]") {
    auto driver = alpacacore::vendor::zwo::create_zwo_efw_filterwheel_by_index(1, 0);

    REQUIRE(driver->get_connected() == false);
    REQUIRE(driver->get_supported_actions().empty());

    // Platform 7 DeviceState: Position throws while disconnected and is
    // omitted, and TimeStamp itself is withheld too, leaving the
    // ASCOM-required empty list.
    const auto state = driver->get_device_state();
    bool has_timestamp = false;
    for (const auto& entry : state) {
        REQUIRE(entry.name != "Connected");
        if (entry.name == "TimeStamp") {
            has_timestamp = true;
        }
    }
    REQUIRE_FALSE(has_timestamp);

    require_alpaca_error([&]() { driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_position(0); }, alpacacore::AlpacaError::NotConnected);
    // Range validation precedes the connection check (ASCOM precedence): a negative
    // position is InvalidValue even while disconnected (matches the ToupTek AFW).
    require_alpaca_error([&]() { driver->set_position(-1); }, alpacacore::AlpacaError::InvalidValue);
    REQUIRE(driver->get_focus_offsets().empty());
    REQUIRE(driver->get_names().empty());
    REQUIRE_NOTHROW(driver->set_focus_offsets({0}));
    REQUIRE_NOTHROW(driver->set_names({"L"}));
    REQUIRE(driver->get_focus_offsets() == std::vector<int>{0});
    REQUIRE(driver->get_names() == std::vector<std::string>{"L"});

    require_alpaca_error([&]() { driver->action("noop", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("noop", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_bool("noop", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_string("noop", false); }, alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("ZWO EFW Filter Wheel Driver - Device metadata", "[zwo][filterwheel][unit]") {
    auto driver = alpacacore::vendor::zwo::create_zwo_efw_filterwheel_by_index(3, 0);

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "ZWO EFW Filter Wheel Driver");
    CHECK(driver->get_driver_info() == "AlpacaCore ZWO EFW Filter Wheel Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 3);
    CHECK(driver->get_unique_id() == "ZWO_EFW_3");
}

// Required case 7 (issue #1863). Position is NotConnected while disconnected, the wheel's slot while idle, the ASCOM
// moving sentinel -1 for as long as the SDK reports the wheel turning and the target once it stops, then
// NotConnected again after a Disconnect. The fake task clock never ages the 100 ms status frame, so a held -1
// frame would be served for the rest of the case.
TEST_CASE("ZWO EFW Filter Wheel Driver - State machine", "[zwo][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    alpacacore::test::FakeZWOEFWSDK sdk;
    sdk.position = 2;
    auto driver = alpacacore::vendor::zwo::create_zwo_efw_filterwheel(0, sdk.id, sdk, clock);
    require_alpaca_error([&] { (void)driver->get_position(); }, alpacacore::AlpacaError::NotConnected);

    driver->set_connected(true);
    CHECK(driver->get_position() == 2);
    sdk.moving_reads = 2;
    driver->set_position(5);
    CHECK(sdk.last_set_position == 5);
    CHECK(driver->get_position() == -1);
    CHECK(driver->get_position() == -1);
    CHECK(driver->get_position() == 5);
    CHECK(driver->get_position() == 5);

    driver->set_connected(false);
    require_alpaca_error([&] { (void)driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("ZWO EFW Filter Wheel Driver - Device Number Assignment", "[zwo][filterwheel][unit]") {
    auto d0 = alpacacore::vendor::zwo::create_zwo_efw_filterwheel_by_index(0, 0);
    auto d1 = alpacacore::vendor::zwo::create_zwo_efw_filterwheel_by_index(1, 0);
    auto d5 = alpacacore::vendor::zwo::create_zwo_efw_filterwheel_by_index(5, 0);

    CHECK(d0->get_device_number() == 0);
    CHECK(d1->get_device_number() == 1);
    CHECK(d5->get_device_number() == 5);
}

TEST_CASE("ZWO EFW Filter Wheel Driver - Unique IDs", "[zwo][filterwheel][unit]") {
    auto d0 = alpacacore::vendor::zwo::create_zwo_efw_filterwheel_by_index(0, 0);
    auto d1 = alpacacore::vendor::zwo::create_zwo_efw_filterwheel_by_index(1, 0);

    CHECK(d0->get_unique_id() != d1->get_unique_id());
}

// Falsified by: the EFW driver dropping the firmware clear at Disconnect (the post-disconnect nullopt), reading the
// firmware from the SDK per hook call (the firmware_calls count), or dropping the serial reset at Disconnect (the id
// assertions).
TEST_CASE("ZWO EFW Filter Wheel Driver - Firmware is read once at connect and cleared at disconnect",
          "[zwo][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakeZWOEFWSDK sdk;
    sdk.firmware = "2.3.4";
    auto driver = alpacacore::vendor::zwo::create_zwo_efw_filterwheel_by_index(0, 0, sdk);
    CHECK_FALSE(driver->get_device_firmware().has_value());
    driver->set_connected(true);
    CHECK(driver->get_unique_id().find("_SN_") != std::string::npos);  // serial read at connect
    CHECK(sdk.firmware_calls == 1);
    for (int i = 0; i < 3; ++i) {
        CHECK(driver->get_device_firmware() == std::optional<std::string>("2.3.4"));
    }
    CHECK(sdk.firmware_calls == 1);  // the hook made no SDK call
    driver->set_connected(false);
    CHECK_FALSE(driver->get_device_firmware().has_value());
    // The rest of the Disconnect reset still runs: the serial is dropped, so the id falls back to the unit id.
    CHECK(driver->get_unique_id().find("_SN_") == std::string::npos);
}

// Falsified by: the EFW driver's connect letting a failed firmware read propagate (the connect then throws), or
// reporting an empty string as a firmware.
TEST_CASE("ZWO EFW Filter Wheel Driver - A failed or empty firmware read does not fail the connect",
          "[zwo][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakeZWOEFWSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_efw_filterwheel(0, sdk.id, sdk);
    sdk.fail_firmware = true;
    REQUIRE_NOTHROW(driver->set_connected(true));
    CHECK(driver->get_connected());
    CHECK_FALSE(driver->get_device_firmware().has_value());
    driver->set_connected(false);

    sdk.fail_firmware = false;
    sdk.firmware.clear();
    REQUIRE_NOTHROW(driver->set_connected(true));
    CHECK(driver->get_connected());
    CHECK_FALSE(driver->get_device_firmware().has_value());
    driver->set_connected(false);
}

// Decision 0016 rule 3: only a finished connect reports a firmware.
// Falsified by: the EFW driver publishing firmware_ before its info read (the failed connect then reports 2.3.4),
// or not clearing firmware_ at the start of a connect (the failed reconnect after a lost link keeps the old
// session's 2.3.4).
TEST_CASE("ZWO EFW Filter Wheel Driver - A connect that fails after the firmware read reports no firmware",
          "[zwo][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    alpacacore::test::FakeZWOEFWSDK sdk;
    sdk.firmware = "2.3.4";
    auto driver = alpacacore::vendor::zwo::create_zwo_efw_filterwheel(0, sdk.id, sdk, clock);
    sdk.fail_info = true;
    require_alpaca_error([&] { driver->set_connected(true); }, alpacacore::AlpacaError::DriverException);
    CHECK(sdk.firmware_calls == 1);  // the firmware read answered before the info read failed
    CHECK_FALSE(driver->get_device_firmware().has_value());

    sdk.fail_info = false;
    driver->set_connected(true);
    REQUIRE(driver->get_device_firmware() == std::optional<std::string>("2.3.4"));
    sdk.remove();  // a lost link keeps the cache until the next Connect or Disconnect
    clock.advance(std::chrono::milliseconds(150));
    require_alpaca_error([&] { (void)driver->get_position(); }, alpacacore::AlpacaError::NotConnected);
    CHECK_THROWS(driver->set_connected(true));
    CHECK_FALSE(driver->get_device_firmware().has_value());
}

// Decision 0016. Falsified by: get_device_firmware() in the EFW driver taking io_mutex_ or mutex_-then-I/O (the
// hook then waits the whole 300 ms status read).
TEST_CASE("ZWO EFW Filter Wheel Driver - Firmware answers while a status read is in flight",
          "[zwo][filterwheel][unit][fake-sdk][getter-stall]") {
    using namespace alpacacore::test;
    alpacacore::test::FakeZWOEFWSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_efw_filterwheel(0, sdk.id, sdk);
    driver->set_connected(true);
    sdk.position_delay = kHoldOpen;
    std::thread reader([&] {
        try {
            (void)driver->get_position();
        } catch (const std::exception&) {
        }
    });
    for (int i = 0; i < 200 && sdk.position_entered.load() == 0; ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    REQUIRE(sdk.position_entered.load() > 0);
    CHECK(timed([&] { CHECK(driver->get_device_firmware().has_value()); }) < kGetterBudget);
    reader.join();
    driver->set_connected(false);
}

// Issue #1991 spec rule 6: every disconnect returns the slot count to unknown, also for a wheel opened by SDK id.
// Falsified by: zwo_filterwheel_driver.cpp set_connected(false) calling slots_.clear_slot_count() only inside the
// `if (wheel_index_.has_value())` block (the by-id wheel then still rejects the 2-entry names after Disconnect).
TEST_CASE("ZWO EFW Filter Wheel Driver - A wheel opened by id accepts any names length after a disconnect",
          "[zwo][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakeZWOEFWSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_efw_filterwheel(0, sdk.id, sdk);
    driver->set_connected(true);
    REQUIRE(driver->get_names().size() == static_cast<std::size_t>(sdk.slot_count));
    require_alpaca_error([&] { driver->set_names({"L", "R"}); }, alpacacore::AlpacaError::InvalidValue);
    driver->set_connected(false);
    REQUIRE_NOTHROW(driver->set_names({"L", "R"}));
    REQUIRE_NOTHROW(driver->set_focus_offsets({1, 2, 3}));
    CHECK(driver->get_names() == std::vector<std::string>{"L", "R"});
    CHECK(driver->get_focus_offsets() == std::vector<int>{1, 2, 3});
}

TEST_CASE("ZWO EFW - a position equal to the connected wheel slot count never reaches the SDK",
          "[zwo][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakeZWOEFWSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_efw_filterwheel(0, sdk.id, sdk);
    driver->set_connected(true);
    driver->set_position(sdk.slot_count - 1);
    REQUIRE(sdk.last_set_position == sdk.slot_count - 1);
    require_alpaca_error([&] { driver->set_position(sdk.slot_count); }, alpacacore::AlpacaError::InvalidValue);
    CHECK(sdk.last_set_position == sdk.slot_count - 1);
}

// Issue #3920: the driver keeps a move's target. Until the wheel reports it Position reads -1, and a move that has not
// reported it after 30 s has failed: Position raises that until the next accepted move or a reconnect. Each case drives
// the fake SDK and a FakeTaskClock from one thread.

// Falsified by: zwo_filterwheel_driver.cpp judge_move_locked() without its deadline branch (Position reads -1 for
// ever).
TEST_CASE("ZWO EFW Filter Wheel Driver - a move that rests on another slot fails after 30 s until the next move",
          "[zwo][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    alpacacore::test::FakeZWOEFWSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_efw_filterwheel(0, sdk.id, sdk, clock);
    driver->set_connected(true);
    driver->set_position(4);
    sdk.position = 2;  // the wheel stops short
    CHECK(driver->get_position() == -1);
    clock.advance(std::chrono::milliseconds(29999));
    CHECK(driver->get_position() == -1);
    clock.advance(std::chrono::milliseconds(1));
    const std::string failure =
        "Filter wheel move to position 4 did not arrive within 30 s: the wheel still reports position 2";
    for (int i = 0; i < 2; ++i) {
        CHECK(alpaca_error_message([&] { (void)driver->get_position(); }, AlpacaError::DriverException) == failure);
    }
    CHECK(driver->get_device_state().empty());  // Position is the only member, and it is omitted
    // Every read was answered: the link is healthy.
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());

    // A move the SDK refuses is no new move: the failure stands.
    sdk.fail_set_position = true;
    require_alpaca_error([&] { driver->set_position(3); }, AlpacaError::DriverException);
    CHECK(alpaca_error_message([&] { (void)driver->get_position(); }, AlpacaError::DriverException) == failure);
    sdk.fail_set_position = false;

    driver->set_position(5);
    CHECK(driver->get_position() == 5);
}

// Falsified by: zwo_filterwheel_driver.cpp publish_connect_state() without move_fault_.clear() (the new session's
// Position raises the old session's failure).
TEST_CASE("ZWO EFW Filter Wheel Driver - a move still turning after 30 s fails until a reconnect",
          "[zwo][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeZWOEFWSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_efw_filterwheel(0, sdk.id, sdk, clock);
    driver->set_connected(true);
    sdk.moving_reads = 1000;
    driver->set_position(4);
    CHECK(driver->get_position() == -1);
    clock.advance(std::chrono::seconds(30));
    CHECK(alpaca_error_message([&] { (void)driver->get_position(); }, AlpacaError::DriverException) ==
          "Filter wheel move to position 4 did not arrive within 30 s: the wheel still reports that it is moving");

    driver->set_connected(false);
    driver->set_connected(true);
    // The new session has sent no move: the SDK's own -1 comes through, with no deadline.
    CHECK(driver->get_position() == -1);
    clock.advance(std::chrono::seconds(60));
    CHECK(driver->get_position() == -1);
}

// Falsified by: zwo_filterwheel_driver.cpp publish_connect_state() without move_.reset() (Position waits for the lost
// session's target and reads -1).
TEST_CASE("ZWO EFW Filter Wheel Driver - a Connect after a wheel lost mid-move waits for no old target",
          "[zwo][filterwheel][unit][fake-sdk][link]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeZWOEFWSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_efw_filterwheel(0, sdk.id, sdk, clock);
    driver->set_connected(true);
    driver->set_position(4);
    sdk.remove();
    require_alpaca_error([&] { (void)driver->get_position(); }, AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    sdk.replug(sdk.id);
    sdk.position = 2;
    driver->set_connected(true);
    clock.advance(std::chrono::seconds(1));  // past the frame the Connect cached
    CHECK(driver->get_position() == 2);
}

// Falsified by: zwo_filterwheel_driver.cpp get_position() raising move_fault_ before its device read (the removed wheel
// stays Connected with the move's failure).
TEST_CASE("ZWO EFW Filter Wheel Driver - a wheel removed after a failed move reads Connected false",
          "[zwo][filterwheel][unit][fake-sdk][link]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeZWOEFWSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_efw_filterwheel(0, sdk.id, sdk, clock);
    driver->set_connected(true);
    driver->set_position(4);
    sdk.position = 2;
    clock.advance(std::chrono::seconds(30));
    require_alpaca_error([&] { (void)driver->get_position(); }, AlpacaError::DriverException);
    sdk.remove();
    clock.advance(std::chrono::seconds(1));
    require_alpaca_error([&] { (void)driver->get_position(); }, AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
}

// Falsified by: zwo_filterwheel_driver.cpp set_position() storing move_ before the SDK call (Position waits for the
// refused target and reads -1 with the wheel at rest on 4).
TEST_CASE("ZWO EFW Filter Wheel Driver - a move refused while the wheel turns keeps the first target",
          "[zwo][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeZWOEFWSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_efw_filterwheel(0, sdk.id, sdk, clock);
    driver->set_connected(true);
    sdk.moving_reads = 1;
    driver->set_position(4);
    require_alpaca_error([&] { driver->set_position(1); }, AlpacaError::InvalidOperation);
    CHECK(sdk.moving_refusals == 1);
    CHECK(driver->get_position() == -1);
    CHECK(driver->get_position() == 4);
}

// Falsified by: zwo_filterwheel_driver.cpp set_connected() taking the seed through fetch_status() (the failed read of
// the Connect counts, and the second failed Position latches the fault).
TEST_CASE("ZWO EFW Filter Wheel Driver - a Position read that fails at Connect neither fails it nor counts as a fault",
          "[zwo][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeZWOEFWSDK sdk;
    sdk.position = 3;
    sdk.fail_reads = true;
    auto driver = alpacacore::vendor::zwo::create_zwo_efw_filterwheel(0, sdk.id, sdk, clock);
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(sdk.position_calls == 1);
    for (int i = 0; i < 2; ++i) {
        CHECK(alpaca_error_message([&] { (void)driver->get_position(); }, AlpacaError::DriverException) == "link down");
    }
    CHECK(driver->get_link_fault().empty());
    sdk.fail_reads = false;
    CHECK(driver->get_position() == 3);
}

// Falsified by: zwo_filterwheel_driver.cpp read_connect_position_locked() without its kMovingPosition return (the first
// Position is a cached -1 and the second still reads -1).
TEST_CASE("ZWO EFW Filter Wheel Driver - a wheel that turns at Connect leaves no moving frame in the cache",
          "[zwo][filterwheel][unit][fake-sdk]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeZWOEFWSDK sdk;
    auto driver = alpacacore::vendor::zwo::create_zwo_efw_filterwheel(0, sdk.id, sdk, clock);
    driver->set_connected(true);
    sdk.moving_reads = 2;
    driver->set_position(4);
    driver->set_connected(false);
    driver->set_connected(true);  // reads the first -1
    CHECK(driver->get_position() == -1);
    CHECK(driver->get_position() == 4);
}

#ifdef ALPACACORE_ENABLE_IOPTRON
TEST_CASE("ZWO EFW Filter Wheel Driver - the test seams refuse another vendor's driver",
          "[zwo][filterwheel][unit][test-seams]") {
    auto other = alpacacore::vendor::ioptron::create_iefw_filterwheel_by_index(0);
    CHECK_THROWS_AS(alpacacore::vendor::zwo::seams_for_testing(*other), std::bad_cast);
}
#endif
