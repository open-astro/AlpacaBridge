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
#include <alpacacore/vendor/gemini/gemini_flatpanel_driver.h>
#include <alpacacore/vendor/gemini/gemini_flatpanel_protocol_wrapper.h>
#include <alpacacore/version.h>

#include <chrono>
#include <functional>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "connect_hold_gate.h"
#include "device_location_test_dir.h"
#include "driver_rig.h"
#include "fake_gemini_flatpanel.h"
#include "fake_gemini_flatpanel_rev2.h"
#include "fake_task_clock.h"

namespace {

using alpacacore::test::require_alpaca_error;

}  // namespace

TEST_CASE("Gemini Flat Panel v2 Driver - Defaults", "[gemini][flatpanel][unit]") {
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel_v2(0, "/dev/ttyUSB0");

    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::CoverCalibrator);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE(driver->get_connected() == false);
    CHECK(driver->get_name() == "Gemini Astro Automatic FlatPanel v2");
    // MaxBrightness is a property: disconnected it refuses (issue #1478), the value is read connected.
    require_alpaca_error([&]() { (void)driver->get_max_brightness(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("Gemini Flat Panel v2 Driver - Device metadata", "[gemini][flatpanel][unit]") {
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel_v2(3, "/dev/ttyUSB0");

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "Gemini Astro Automatic FlatPanel v2 Driver");
    CHECK(driver->get_driver_info() == "AlpacaCore Gemini Flat Panel v2 Driver");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 2);
    CHECK(driver->get_unique_id() == "GEMINI_FLATPANEL_V2_3");
}

TEST_CASE("Gemini Flat Panel v2 Driver - Firmware unavailable when disconnected", "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::FakeGeminiFlatPanel panel;
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel_v2(0, panel.slave_path(), 9600);
    REQUIRE(driver->get_device_firmware() == std::nullopt);

    // Firmware is read from the panel at connect, so it is only known while
    // connected. Disconnected, the web UI shows no firmware row: the cached
    // string from the last connect must be gone.
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(driver->get_device_firmware() == std::optional<std::string>("107"));

    driver->set_connected(false);
    REQUIRE(driver->get_connected() == false);
    REQUIRE(driver->get_device_firmware() == std::nullopt);
}

TEST_CASE("Gemini Flat Panel v2 Driver - Not connected throws", "[gemini][flatpanel][unit]") {
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel_v2(0, "/dev/ttyUSB0");

    // Every property/method that needs a live link must throw NotConnected
    // (0x407) so ConformU sees the correct Alpaca error number.
    require_alpaca_error([&]() { driver->get_brightness(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_max_brightness(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_calibrator_state(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_calibrator_changing(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_cover_state(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { (void)driver->get_cover_moving(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->calibrator_off(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->calibrator_on(128); }, alpacacore::AlpacaError::NotConnected);

    // Unlike the Cover Lite (light-only, no motor -- these three always
    // throw MethodNotImplemented, connected or not), this model HAS a
    // motorized cover, so OpenCover/CloseCover/HaltCover are real operations
    // gated by connection state like everything else, not a structurally
    // absent capability.
    require_alpaca_error([&]() { driver->open_cover(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->close_cover(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->halt_cover(); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("Gemini Flat Panel v2 Driver - Unsupported actions", "[gemini][flatpanel][unit]") {
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel_v2(0, "/dev/ttyUSB0");

    CHECK(driver->get_supported_actions().empty());
    CHECK(driver->can_action("anything") == false);

    require_alpaca_error([&]() { driver->action("noop", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("noop", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_bool("noop", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_string("noop", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("Gemini Flat Panel v2 Driver - Motorized cover is a real capability, not structurally absent",
          "[gemini][flatpanel][unit]") {
    // This is the key contrast with the Cover Lite (test_gemini_flatpanel.cpp
    // "No motorized cover" cases): there, OpenCover/CloseCover/HaltCover throw
    // MethodNotImplemented once connected, because the capability doesn't
    // exist on that hardware at all. Here it does exist, so the SAME calls
    // must never throw MethodNotImplemented; while disconnected they throw
    // NotConnected (asserted above), as the Lite's do.
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel_v2(0, "/dev/ttyUSB0");

    try {
        driver->open_cover();
        FAIL("Expected AlpacaException");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() != alpacacore::AlpacaError::MethodNotImplemented);
        CHECK(ex.error_code() == alpacacore::AlpacaError::NotConnected);
    }
    try {
        driver->halt_cover();
        FAIL("Expected AlpacaException");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() != alpacacore::AlpacaError::MethodNotImplemented);
        CHECK(ex.error_code() == alpacacore::AlpacaError::NotConnected);
    }

    // Connected, the same members are real operations: neither throws MethodNotImplemented or anything else.
    alpacacore::test::FakeGeminiFlatPanel panel;
    auto connected = alpacacore::vendor::gemini::create_gemini_flatpanel_v2(0, panel.slave_path(), 9600);
    connected->set_connected(true);
    REQUIRE(connected->get_connected());
    CHECK_NOTHROW(connected->halt_cover());
    CHECK_NOTHROW(connected->open_cover());
}

TEST_CASE("Gemini Flat Panel v2 Driver - Value range validation", "[gemini][flatpanel][unit]") {
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel_v2(0, "/dev/ttyUSB0");

    // Out-of-range brightness must throw InvalidValue (0x401), not normalize,
    // and range validation happens BEFORE the connection check.
    require_alpaca_error([&]() { driver->calibrator_on(-1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->calibrator_on(256); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->calibrator_on(1000); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_brightness(-5); }, alpacacore::AlpacaError::InvalidValue);

    // In-range boundary values pass validation, then hit NotConnected.
    require_alpaca_error([&]() { driver->calibrator_on(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->calibrator_on(255); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("Gemini Flat Panel v2 Driver - State machine", "[gemini][flatpanel][unit]") {
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel_v2(0, "/dev/ttyUSB0");

    // Not connecting and not connected at rest.
    REQUIRE(driver->get_connecting() == false);
    REQUIRE(driver->get_connected() == false);

    // Platform 7 DeviceState: while disconnected the operational getters throw
    // and are omitted, and TimeStamp itself is withheld too, leaving the
    // ASCOM-required empty list. The non-compliant "Connected"
    // entry must never appear.
    const auto state = driver->get_device_state();
    bool has_timestamp = false;
    for (const auto& entry : state) {
        REQUIRE(entry.name != "Connected");
        REQUIRE(entry.name != "CoverState");
        REQUIRE(entry.name != "CalibratorState");
        if (entry.name == "TimeStamp") {
            has_timestamp = true;
        }
    }
    REQUIRE_FALSE(has_timestamp);
}

TEST_CASE("Gemini Flat Panel v2 Driver - Create by index for auto-detect", "[gemini][flatpanel][unit]") {
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel_v2_by_index(1, 0);

    REQUIRE(driver->get_device_number() == 1);
    REQUIRE(driver->get_connected() == false);
    CHECK(driver->get_unique_id() == "GEMINI_FLATPANEL_V2_1");
}

// The index the factory is given must reach the connect-time port search: index 1 picks the second port found.
TEST_CASE("Gemini Flat Panel v2 Driver - auto-detect connects the port at the factory's index",
          "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::TempLocationDir store;
    alpacacore::test::FakeGeminiFlatPanel first;
    alpacacore::test::FakeGeminiFlatPanel second;
    alpacacore::vendor::gemini::GeminiFlatPanelScanHooks hooks;
    hooks.enumerate = [&] {
        return std::vector<alpacacore::vendor::gemini::GeminiFlatPanelPortInfo>{{first.slave_path(), ""},
                                                                                {second.slave_path(), ""}};
    };
    alpacacore::vendor::gemini::set_gemini_flatpanel_scan_hooks_for_testing(std::move(hooks));
    struct Unhook {
        ~Unhook() { alpacacore::vendor::gemini::set_gemini_flatpanel_scan_hooks_for_testing({}); }
    } unhook;

    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel_v2_by_index(0, 1);
    driver->assign_unique_id("0b3f5a52-7d2e-4c1a-9a53-2f6a1c0d8e11");
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(second.count(">H#") > 0);
    CHECK(first.commands().empty());  // index 0 was never opened
}

TEST_CASE("Gemini Flat Panel v2 Driver - connected, MaxBrightness is 255 and Brightness is 0 while the light is off",
          "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::FakeGeminiFlatPanel panel;
    // The panel remembers a level while its light is off; ICoverCalibratorV2 wants Brightness 0 then (issue #1478).
    panel.set_reply_override(">J#", "*J128#");
    panel.set_reply_override(">S#", "*S19001#");
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel_v2(0, panel.slave_path(), 9600);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    CHECK(driver->get_max_brightness() == 255);
    REQUIRE(driver->get_calibrator_state() == alpacacore::CalibratorState::Off);
    CHECK(driver->get_brightness() == 0);
}

TEST_CASE("Gemini Flat Panel v2 Driver - CoverMoving is true exactly when CoverState is Moving",
          "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::FakeGeminiFlatPanel panel;
    // Rev2 frame: id 19, motor 0, light 0, cover 0 = Moving, with no OpenCover/CloseCover in flight (issue #1478).
    panel.set_reply_override(">S#", "*S19000#");
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel_v2(0, panel.slave_path(), 9600);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    REQUIRE(driver->get_cover_state() == alpacacore::CoverState::Moving);
    CHECK(driver->get_cover_moving());
}

// The Rev2 firmware of the fake (fake_gemini_flatpanel_rev2.h, the v2's fake ConformU row): ">S#" in the Rev2 layout
// "*S19<motor><light><cover>#" (parse_rev2_status() refuses the Pro layout's missing 19/99 id), and the exact
// "*OOpened#" / "*CClosed#" acks the Rev2 driver requires (a Pro "*O405#" ack fails the open, CoverState Error).
TEST_CASE("Gemini Flat Panel v2 Driver - FakeGeminiFlatPanelRev2 answers as the v2 panel",
          "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::FakeGeminiFlatPanelRev2 panel;
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel_v2(0, panel.slave_path(), 9600);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_device_firmware() == std::optional<std::string>("408"));
    REQUIRE(driver->get_cover_state() == alpacacore::CoverState::Closed);

    const auto settles_at = [&](alpacacore::CoverState want) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (driver->get_cover_moving() && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        return driver->get_cover_state() == want;
    };
    driver->open_cover();
    REQUIRE(settles_at(alpacacore::CoverState::Open));
    CHECK(panel.cover() == 2);
    driver->close_cover();
    REQUIRE(settles_at(alpacacore::CoverState::Closed));
    CHECK(panel.cover() == 1);

    // The connect's state seed reads the light from the same ">S#" layout.
    driver->calibrator_on(100);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (driver->get_calibrator_changing() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    REQUIRE(panel.light_on());
    driver->set_connected(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_calibrator_state() == alpacacore::CalibratorState::Ready);
    CHECK(driver->get_brightness() == 100);
}

TEST_CASE("Gemini Flat Panel v2 Driver - the clock factory connects a Rev2 panel on its clock",
          "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::FakeTaskClock clock;  // before the driver, which waits on it
    alpacacore::test::FakeGeminiFlatPanelRev2 panel;
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel_v2(0, panel.slave_path(), 9600, clock);
    CHECK(driver->get_name() == "Gemini Astro Automatic FlatPanel v2");
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(driver->get_device_firmware() == std::optional<std::string>("408"));
    CHECK(driver->get_cover_state() == alpacacore::CoverState::Closed);  // parsed as the Rev2 layout
    driver->set_connected(false);
}

TEST_CASE("Gemini Flat Panel v2 Driver - a cover command while one is in flight is refused",
          "[gemini][flatpanel][unit][fake]") {
    alpacacore::test::FakeGeminiFlatPanelRev2 panel;
    auto driver = alpacacore::vendor::gemini::create_gemini_flatpanel_v2(0, panel.slave_path());
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    // The >O# reply is held until release(): the open stays in flight however slow the runner is.
    alpacacore::test::ConnectHoldGate gate;
    panel.set_reply_delay(">O#", std::chrono::milliseconds(300));
    driver->open_cover();
    REQUIRE(gate.wait_entered(std::chrono::seconds(10)));
    require_alpaca_error([&] { driver->close_cover(); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&] { driver->open_cover(); }, alpacacore::AlpacaError::InvalidOperation);
    gate.release();
    CHECK(alpacacore::test::wait_until([&] { return driver->get_cover_state() == alpacacore::CoverState::Open; }));
    CHECK(panel.count(">O#") == 1);
    CHECK(panel.count(">C#") == 0);
    driver->set_connected(false);
}
