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
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/touptek/touptek_camera_driver.h>
#include <alpacacore/vendor/touptek/touptek_thermal_switch_driver.h>
#include <alpacacore/version.h>

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
#include <alpacacore/vendor/remotealpaca/remotealpaca_switch_driver.h>
#endif

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <functional>
#include <future>
#include <limits>
#include <string>
#include <string_view>
#include <typeinfo>
#include <utility>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_task_clock.h"
#include "fake_touptek_sdk.h"

namespace {

using alpacacore::test::require_alpaca_error;

}  // namespace

TEST_CASE("ToupTek Thermal Switch Driver - Defaults", "[touptek][switch][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0);

    REQUIRE(driver != nullptr);
    REQUIRE(driver->get_device_type() == alpacacore::DeviceType::Switch);
    REQUIRE(driver->get_device_number() == 0);
    REQUIRE_FALSE(driver->get_connected());
    REQUIRE(driver->get_name() == "ToupTek Thermal Switch");
    // Disconnected, the bound is the potential element count (dew heater + fan +
    // tail LED); the per-model count is probed at connect.
    REQUIRE(driver->get_max_switch() == 3);
}

TEST_CASE("ToupTek Thermal Switch Driver - Device metadata", "[touptek][switch][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(3, 0);

    CHECK(driver->get_device_number() == 3);
    CHECK(driver->get_description() == "ToupTek camera dew heater and fan switch");
    CHECK(driver->get_driver_info() == "AlpacaCore ToupTek Thermal Switch");
    CHECK(driver->get_driver_version() == alpacacore::kVersion);
    CHECK(driver->get_interface_version() == 3);
    // Without a connected camera the serial number is unknown, so the unique id
    // falls back to the device number.
    CHECK(driver->get_unique_id() == "TOUPTEK_THERMALSW_3");
}

TEST_CASE("ToupTek Thermal Switch Driver - Not connected throws", "[touptek][switch][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0);

    require_alpaca_error([&]() { driver->get_switch_value(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_switch_value(0, 0.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_switch(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_switch(0, false); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_switch_name(1); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_can_write(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_min_switch_value(0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_max_switch_value(1); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("ToupTek Thermal Switch Driver - Unsupported actions", "[touptek][switch][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0);

    CHECK(driver->get_supported_actions().empty());
    CHECK_FALSE(driver->can_action("anything"));

    require_alpaca_error([&]() { driver->action("test", ""); }, alpacacore::AlpacaError::ActionNotImplemented);
    require_alpaca_error([&]() { driver->command_blind("test", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_bool("test", false); }, alpacacore::AlpacaError::MethodNotImplemented);
    require_alpaca_error([&]() { driver->command_string("test", false); },
                         alpacacore::AlpacaError::MethodNotImplemented);
}

TEST_CASE("ToupTek Thermal Switch Driver - Invalid Switch ID", "[touptek][switch][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0);

    // ID validation must run before the connection check: an out-of-range ID
    // throws InvalidValue even while disconnected (ASCOM spec), not NotConnected.
    REQUIRE_FALSE(driver->get_connected());
    require_alpaca_error([&]() { driver->get_switch(3); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_switch(-1); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_switch_value(3); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_switch_value(3, 50.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_state_change_complete(3); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_switch_name(3); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_can_write(3); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->get_switch_step(3); }, alpacacore::AlpacaError::InvalidValue);
}

TEST_CASE("ToupTek Thermal Switch Driver - Async not supported", "[touptek][switch][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0);

    // Async members validate the ID, then require a connection. Out-of-range ID
    // still wins.
    require_alpaca_error([&]() { driver->set_async(3, true); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_async_value(3, 50.0); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_async(0, true); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->set_async_value(0, 50.0); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_can_async(0); }, alpacacore::AlpacaError::NotConnected);

    // Connected over the fake: no switch is asynchronous.
    alpacacore::test::FakeToupTekSDK fake;
    fake.cameras.push_back(alpacacore::test::FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One"));
    auto connected = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake);
    connected->set_connected(true);
    for (int id = 0; id < 3; ++id) {
        CHECK_FALSE(connected->get_can_async(id));
        require_alpaca_error([&]() { connected->set_async(id, true); }, alpacacore::AlpacaError::NotImplemented);
        require_alpaca_error([&]() { connected->set_async_value(id, 1.0); }, alpacacore::AlpacaError::NotImplemented);
    }
    connected->set_connected(false);
}

// Decision 0024. Falsified by: touptek_thermal_switch_driver.cpp get_name() returning "ToupTek Thermal Switch"
// while connected.
TEST_CASE("ToupTek Thermal Switch Driver - the Name is the camera model and Thermal Switch",
          "[touptek][switch][unit]") {
    alpacacore::test::FakeToupTekSDK fake;
    fake.cameras.push_back(alpacacore::test::FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One"));
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake);
    CHECK(driver->get_name() == "ToupTek Thermal Switch");
    driver->set_connected(true);
    CHECK(driver->get_name() == "ToupTek FakeCam One Thermal Switch");  // the fake's camera name has no brand
    driver->set_connected(false);
}

TEST_CASE("ToupTek Thermal Switch Driver - State machine", "[touptek][switch][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0);

    REQUIRE_FALSE(driver->get_connected());
    REQUIRE_FALSE(driver->get_connecting());
    // DeviceState is empty while disconnected per the DeviceState contract.
    {
        // DeviceState is the empty list while disconnected: the SwitchDriver
        // base builds it from the public getters, which throw NotConnected and
        // are omitted, and TimeStamp itself is withheld too (ASCOM read-all FAQ).
        const auto state = driver->get_device_state();
        REQUIRE(state.empty());
    }
    require_alpaca_error([&]() { driver->get_state_change_complete(0); }, alpacacore::AlpacaError::NotConnected);
}

TEST_CASE("ToupTek Thermal Switch Driver - Connect fails on invalid camera index", "[touptek][switch][unit]") {
    // With no camera attached connect throws NotConnected before the index is
    // looked at, so the index check needs one attached camera.
    alpacacore::test::FakeToupTekSDK fake;
    fake.cameras.push_back(alpacacore::test::FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One"));
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 999, fake);

    require_alpaca_error([&]() { driver->set_connected(true); }, alpacacore::AlpacaError::InvalidValue);
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.physical_opens == 0);
}

// Falsified by: touptek_thermal_switch_driver.cpp get_switch_description drops the " (<camera name>)" suffix,
//   set_switch_name writes the wrong element, or get_state_change_complete returns false.
TEST_CASE("ToupTek Thermal Switch Driver - Connected names, descriptions and state change", "[touptek][switch][unit]") {
    alpacacore::test::FakeToupTekSDK fake;
    fake.cameras.push_back(alpacacore::test::FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One"));
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(driver->get_max_switch() == 3);

    // Every element is writable (dew heater, fan, tail LED); no read-only id exists to test.
    CHECK(driver->get_switch_description(0) == "ToupTek camera anti-fog dew heater level (FakeCam One)");
    CHECK(driver->get_switch_description(1) ==
          "ToupTek camera radiator fan speed; it cannot be turned off while the cooler is on (FakeCam One)");
    for (int id = 0; id < 3; ++id) {
        CHECK(driver->get_can_write(id));
        CHECK(driver->get_state_change_complete(id));
    }

    driver->set_switch_name(1, "Radiator");
    CHECK(driver->get_switch_name(1) == "Radiator");
    CHECK(driver->get_switch_name(0) == "DewHeater");
    CHECK(driver->get_switch_description(1) ==
          "ToupTek camera radiator fan speed; it cannot be turned off while the cooler is on (FakeCam One)");

    for (const int id : {-1, 3}) {
        require_alpaca_error([&]() { (void)driver->get_switch_description(id); },
                             alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { driver->set_switch_name(id, "x"); }, alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { (void)driver->get_state_change_complete(id); },
                             alpacacore::AlpacaError::InvalidValue);
    }
    driver->set_connected(false);
}

// Falsified by: touptek_thermal_switch_driver.cpp:386 get_max_switch_value returning min_value, :389 get_switch_step
//   returning a value other than 1, or get_can_async returning true.
TEST_CASE("ToupTek Thermal Switch Driver - Connected capability and range members", "[touptek][switch][unit]") {
    alpacacore::test::FakeToupTekSDK fake;
    fake.cameras.push_back(alpacacore::test::FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One"));
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    REQUIRE(driver->get_max_switch() == 3);

    // Ranges come from the fake SDK: heat level 0-10 (get_heat_max), fan 0-3 (max_fan_speed), tail LED 0-1.
    const double expected_max[] = {10.0, 3.0, 1.0};
    for (int id = 0; id < 3; ++id) {
        CHECK(driver->get_can_write(id));
        CHECK_FALSE(driver->get_can_async(id));
        CHECK(driver->get_min_switch_value(id) == 0.0);
        CHECK(driver->get_max_switch_value(id) == expected_max[id]);
        CHECK(driver->get_switch_step(id) == 1.0);
    }

    for (const int id : {-1, 3}) {
        require_alpaca_error([&]() { (void)driver->get_can_write(id); }, alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { (void)driver->get_can_async(id); }, alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { (void)driver->get_min_switch_value(id); }, alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { (void)driver->get_max_switch_value(id); }, alpacacore::AlpacaError::InvalidValue);
        require_alpaca_error([&]() { (void)driver->get_switch_step(id); }, alpacacore::AlpacaError::InvalidValue);
    }
    driver->set_connected(false);
}

// Issue #1993: on the ATR2600M the firmware stops the cooler when the fan stops and leaves it off when the fan
// returns, so the switch refuses fan off while the camera reports its cooler on. Falsified by:
// touptek_thermal_switch_driver.cpp write_element_value() sending put_fan(0) without the cooler_running_locked() check.
TEST_CASE("ToupTek Thermal Switch Driver - fan off is refused while the cooler runs", "[touptek][switch][unit]") {
    alpacacore::test::FakeToupTekSDK fake;
    fake.cameras.push_back(alpacacore::test::FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One"));
    auto camera = alpacacore::vendor::touptek::create_touptek_camera(0, 0, fake);
    auto thermal = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake);
    camera->set_connected(true);
    thermal->set_connected(true);
    REQUIRE(camera->get_connected());
    REQUIRE(thermal->get_connected());
    REQUIRE(thermal->get_switch_name(1) == "Fan");

    camera->set_cooler_on(true);
    REQUIRE(camera->get_cooler_on());
    require_alpaca_error([&]() { thermal->set_switch_value(1, 0.0); }, alpacacore::AlpacaError::InvalidOperation);
    require_alpaca_error([&]() { thermal->set_switch(1, false); }, alpacacore::AlpacaError::InvalidOperation);
    CHECK(camera->get_cooler_on());  // still cooling
    CHECK(thermal->get_switch_value(1) > 0.0);
    try {
        thermal->set_switch_value(1, 0.0);
        FAIL("fan off was accepted while the cooler runs");
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(std::string(e.what()).find("Turn the cooler off") != std::string::npos);
    }
    // Other fan speeds and the other elements still write while cooling.
    thermal->set_switch_value(1, 3.0);
    CHECK(thermal->get_switch_value(1) == 3.0);
    thermal->set_switch_value(0, 5.0);
    CHECK(thermal->get_switch_value(0) == 5.0);
    CHECK(camera->get_cooler_on());

    // With the cooler off, the fan turns off as before.
    camera->set_cooler_on(false);
    thermal->set_switch_value(1, 0.0);
    CHECK(thermal->get_switch_value(1) == 0.0);

    thermal->set_connected(false);
    camera->set_connected(false);
}

// Decision 0009 rules 1 and 5. Falsified by: touptek_thermal_switch_driver.cpp without its get_link_fault()
//   override (the base returns "" while reads throw "communications compromised").
TEST_CASE("ToupTek Thermal Switch Driver - a latched link fault is the get_link_fault text until a good read",
          "[touptek][switch][unit]") {
    alpacacore::test::FakeToupTekSDK fake;
    fake.cameras.push_back(alpacacore::test::FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One"));
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    // Connect resets the cache and a failed refill drops the frame, so every read below reaches the SDK.
    fake.throw_from.insert("get_heat");
    for (int i = 0; i < 2; ++i) {
        require_alpaca_error([&]() { (void)driver->get_switch_value(0); }, alpacacore::AlpacaError::DriverException);
    }
    CHECK(driver->get_link_fault().empty());  // below the threshold: no latch yet
    try {
        (void)driver->get_switch_value(0);
        FAIL("third consecutive failure must throw");
    } catch (const alpacacore::AlpacaException& ex) {
        CHECK(ex.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(ex.what()).find("communications compromised") != std::string::npos);
        REQUIRE_FALSE(driver->get_link_fault().empty());
        CHECK(std::string(ex.what()).find(driver->get_link_fault()) != std::string::npos);
    }
    CHECK(driver->get_connected());

    fake.throw_from.clear();
    (void)driver->get_switch_value(0);
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
}

TEST_CASE("ToupTek thermal switch refuses writes before the cooler check during a link fault",
          "[touptek][switch][unit][link][4168]") {
    using alpacacore::test::latch_status_fault;
    using alpacacore::test::thrown_by;
    alpacacore::test::FakeToupTekSDK fake;
    fake.cameras.push_back(alpacacore::test::FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One"));
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake);
    driver->set_connected(true);
    fake.throw_from.insert("get_heat");
    const auto fault = latch_status_fault(*driver, [&] { driver->get_switch_value(0); });
    fake.throw_from.clear();

    CHECK(thrown_by([&] { driver->set_switch(1, false); }) == fault);
    CHECK(thrown_by([&] { driver->set_switch_value(0, 1); }) == fault);
    CHECK(fake.call_count("get_tec_enable") == 0);
    CHECK(fake.call_count("put_fan") == 0);
    CHECK(fake.call_count("put_heat") == 0);
    driver->get_switch_value(0);
    driver->set_switch_value(0, 1);
    CHECK(fake.call_count("put_heat") == 1);
}

// Decision 0009 rule 2(b), issue #3253: a latched status fault that has stood for util::kLinkStalenessBound on the
// task clock is a lost link, found by the next failed read (the driver has no poll).
// Falsified by: touptek_thermal_switch_driver.cpp read_value() without lose_link_if_fault_stale_locked() in its catch
// (the fault stands for ever with Connected true), or that function passing link_.mark_lost() another time than
// clock_.now() (a wrong loss stamp), or not closing the camera at the loss (close_camera not called), or a Connect
// that leaves the loss reason in get_link_fault().
TEST_CASE("ToupTek Thermal Switch Driver - a status fault standing for the staleness bound loses the link",
          "[touptek][switch][unit][link]") {
    namespace AlpacaError = alpacacore::AlpacaError;
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    alpacacore::test::FakeToupTekSDK fake;
    fake.cameras.push_back(alpacacore::test::FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One"));
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    fake.throw_from.insert("get_heat");
    for (int i = 0; i < 3; ++i) {  // the third failed read latches the fault
        require_alpaca_error([&] { (void)driver->get_switch_value(0); }, AlpacaError::DriverException);
    }
    clock.advance(alpacacore::util::kLinkStalenessBound - std::chrono::seconds(1));
    require_alpaca_error([&] { (void)driver->get_switch_value(0); }, AlpacaError::DriverException);
    CHECK(driver->get_connected());  // just under the bound: a fault (rule 1)

    clock.advance(std::chrono::seconds(1));
    const auto lost_at = clock.now();
    const int closes = fake.call_count("close_camera");
    require_alpaca_error([&] { (void)driver->get_switch_value(0); }, AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_device_state().empty());
    CHECK(driver->get_link_fault().find("gave no good status reply for 30 s") != std::string::npos);
    CHECK(fake.call_count("close_camera") == closes + 1);  // the camera may still be attached
    require_alpaca_error([&] { driver->set_switch_value(0, 1.0); }, AlpacaError::NotConnected);
    clock.advance(std::chrono::seconds(5));
    require_alpaca_error([&] { (void)driver->get_switch_value(0); }, AlpacaError::NotConnected);
    CHECK(alpacacore::vendor::touptek::consume_link_lost_at_for_testing(*driver) == lost_at);  // once (rule 3)
    CHECK(fake.call_count("open_camera_by_id") == 1);  // nothing reopened it (rule 4)

    // The next Connect relinks with a fresh open and clears the reason.
    fake.throw_from.clear();
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(fake.call_count("open_camera_by_id") == 2);
    CHECK(driver->get_link_fault().empty());
    (void)driver->get_switch_value(0);
    driver->set_connected(false);
}

// Issue #3635: a pulled device can answer its reads from the open handle with success (a pulled AAF reads 0), so the
// refill's device check is what fails; the fault latches and the staleness bound loses the link.
// Falsified by: touptek_thermal_switch_driver.cpp fetch_status() without its sdk_.check_device_answers(handle_) call
// (the heater reads 0 with Connected true for ever).
TEST_CASE("ToupTek Thermal Switch Driver - a pulled camera latches the fault and is lost after the bound",
          "[touptek][switch][unit][link]") {
    namespace AlpacaError = alpacacore::AlpacaError;
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    alpacacore::test::FakeToupTekSDK fake;
    fake.cameras.push_back(alpacacore::test::FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One"));
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    fake.set_device_pulled(true);
    clock.advance(std::chrono::milliseconds(150));
    for (int i = 0; i < 3; ++i) {  // the third failed read latches the fault
        require_alpaca_error([&] { (void)driver->get_switch_value(0); }, AlpacaError::DriverException);
    }
    CHECK(driver->get_connected());  // a fault first (rule 1)
    CHECK(driver->get_link_fault().find("E_GEN_FAILURE") != std::string::npos);

    clock.advance(alpacacore::util::kLinkStalenessBound);
    require_alpaca_error([&] { (void)driver->get_switch_value(0); }, AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());

    fake.set_device_pulled(false);
    driver->set_connected(false);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    (void)driver->get_switch_value(0);
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
}

// Issue #3635: a camera that refuses the firmware read at connect is never checked again.
// Falsified by: touptek_thermal_switch_driver.cpp fetch_status() calling sdk_.check_device_answers(handle_) without
// its device_check_ guard (every refill fails with NotImplemented and the fault latches).
TEST_CASE("ToupTek Thermal Switch Driver - a camera that refuses the device check at connect is read without it",
          "[touptek][switch][unit][link]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeToupTekSDK fake;
    fake.refuses_device_check = true;
    fake.cameras.push_back(alpacacore::test::FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One"));
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake, clock);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    CHECK(fake.call_count("check_device_answers") == 1);  // asked once, at connect
    for (int i = 0; i < 4; ++i) {
        clock.advance(std::chrono::milliseconds(150));
        (void)driver->get_switch_value(0);
    }
    CHECK(fake.call_count("check_device_answers") == 1);
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
}

// Falsified by: touptek_thermal_switch_driver.cpp lose_link_if_fault_stale_locked() letting a close_camera failure
// escape (the loss would surface as the close error, not NotConnected), or not marking the link lost before the close.
TEST_CASE("ToupTek Thermal Switch Driver - a failing close at the loss does not undo the loss",
          "[touptek][switch][unit][link]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeToupTekSDK fake;
    fake.cameras.push_back(alpacacore::test::FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One"));
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake, clock);
    driver->set_connected(true);
    fake.throw_from.insert("get_heat");
    for (int i = 0; i < 3; ++i) {
        CHECK_THROWS(driver->get_switch_value(0));
    }
    clock.advance(alpacacore::util::kLinkStalenessBound);
    fake.throw_from.insert("close_camera");
    require_alpaca_error([&] { (void)driver->get_switch_value(0); }, alpacacore::AlpacaError::NotConnected);
    CHECK_FALSE(driver->get_connected());
    CHECK_FALSE(driver->get_link_fault().empty());
    fake.throw_from.clear();
}

// A read that began before a Disconnect and Connect finds a stale fault after them: the new link stays up.
// Falsified by: link_epoch.h mark_lost() storing the reason before its CAS check on the captured word
// (a refused loss leaves the old session's reason on the new one: the read says NotConnected, not DriverException).
TEST_CASE("ToupTek Thermal Switch Driver - a stale fault met by a read from before a relink keeps the new link",
          "[touptek][switch][unit][link][timing]") {
    alpacacore::test::FakeTaskClock clock;
    alpacacore::test::FakeToupTekSDK fake;
    fake.cameras.push_back(alpacacore::test::FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One"));
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake, clock);
    driver->set_connected(true);
    fake.throw_from.insert("get_heat");
    for (int i = 0; i < 3; ++i) {
        CHECK_THROWS(driver->get_switch_value(0));
    }
    clock.advance(alpacacore::util::kLinkStalenessBound);
    std::atomic<bool> slow{true};
    fake.before_call = [&](const std::string& fn) {  // the read holds the I/O lock for the delay, then fails
        if (fn == "get_heat" && slow.load()) std::this_thread::sleep_for(std::chrono::milliseconds(300));
    };
    const int before = fake.call_count("get_heat");
    auto read = std::async(std::launch::async, [&] {
        return alpacacore::test::worker_code_of([&] { (void)driver->get_switch_value(0); });
    });
    REQUIRE(alpacacore::test::wait_until([&] { return fake.call_count("get_heat") > before; }));
    auto disconnect = std::async(std::launch::async, [&] { driver->set_connected(false); });  // new epoch at once
    CHECK(read.get() == alpacacore::AlpacaError::DriverException);  // not the loss: that link was already gone
    disconnect.get();
    slow.store(false);
    fake.throw_from.clear();
    driver->set_connected(true);
    CHECK(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    driver->set_connected(false);
    fake.before_call = nullptr;
}

// A read whose refill failed finds a stale fault only after a Disconnect and Connect ran in its gap (the read-gap
// seam): the fault is the new session's own, but mark_lost() refuses the word the read captured, so the new session
// stays up. The [timing] case above reaches that refusal only when its read wins the I/O lock over the Disconnect's
// reset (CI run 48690993813 missed it); this one reaches it on every run.
TEST_CASE("ToupTek Thermal Switch Driver - a stale fault met after a relink in the read's gap keeps the new link",
          "[touptek][switch][unit][link]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    alpacacore::test::FakeToupTekSDK fake;
    fake.cameras.push_back(alpacacore::test::FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One"));
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake, clock);
    driver->set_connected(true);
    bool relinked = false;
    int closes = 0;
    alpacacore::vendor::touptek::seams_for_testing(*driver).read_gap.set([&] {
        if (relinked) return;  // the new session's own failed reads below pass through here too
        relinked = true;
        fake.throw_from.clear();
        driver->set_connected(false);
        driver->set_connected(true);
        fake.throw_from.insert("get_heat");
        clock.advance(std::chrono::milliseconds(150));  // past a frame the connect may have left
        // The third failed read latches the new session's fault.
        for (int i = 0; i < 3; ++i) {
            CHECK_THROWS(driver->get_switch_value(0));
        }
        clock.advance(alpacacore::util::kLinkStalenessBound);
        closes = fake.call_count("close_camera");
    });
    fake.throw_from.insert("get_heat");
    clock.advance(std::chrono::milliseconds(150));
    require_alpaca_error([&] { (void)driver->get_switch_value(0); }, alpacacore::AlpacaError::DriverException);
    REQUIRE(relinked);
    CHECK(driver->get_connected());
    // The new session's own fault stands, but no loss reason: the refused loss left the link alone.
    CHECK(driver->get_link_fault().find("gave no good status reply") == std::string::npos);
    CHECK(fake.call_count("close_camera") == closes);  // the new session's open stays
    CHECK_FALSE(alpacacore::vendor::touptek::consume_link_lost_at_for_testing(*driver).has_value());
    alpacacore::vendor::touptek::seams_for_testing(*driver).read_gap.set(nullptr);
    fake.throw_from.clear();
    (void)driver->get_switch_value(0);
    driver->set_connected(false);
}

// Decision 0009 rule 5, issue #3253: a Disconnect of a lost link still runs although Connected already reads false;
// it drops the kept loss reason and does not release the shared open a second time.
// Falsified by: touptek_thermal_switch_driver.cpp set_connected() early return without
// `&& (connected || link_.reason().empty())` (the Disconnect returns at once and get_link_fault() keeps the loss
// reason).
TEST_CASE("ToupTek Thermal Switch Driver - a Disconnect of a lost link clears the loss reason",
          "[touptek][switch][unit][link]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    alpacacore::test::FakeToupTekSDK fake;
    fake.cameras.push_back(alpacacore::test::FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One"));
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake, clock);
    driver->set_connected(true);
    fake.throw_from.insert("get_heat");
    for (int i = 0; i < 3; ++i) {  // the third failed read latches the fault
        CHECK_THROWS(driver->get_switch_value(0));
    }
    clock.advance(alpacacore::util::kLinkStalenessBound);
    require_alpaca_error([&] { (void)driver->get_switch_value(0); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE_FALSE(driver->get_link_fault().empty());
    const int closes = fake.call_count("close_camera");

    driver->set_connected(false);
    CHECK_FALSE(driver->get_connected());
    CHECK(driver->get_link_fault().empty());
    CHECK(fake.call_count("close_camera") == closes);  // the loss already released it

    fake.throw_from.clear();
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    (void)driver->get_switch_value(0);
    driver->set_connected(false);
}

// --- Line coverage (#2892): each case reaches its lines through FakeToupTekSDK ---

TEST_CASE("ToupTek Thermal Switch Driver - the destructor of a connected switch whose close throws does not throw",
          "[touptek][switch][unit][coverage]") {
    alpacacore::test::FakeToupTekSDK fake;
    fake.cameras.push_back(alpacacore::test::FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One"));
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());
    fake.fail_from("close_camera");
    driver.reset();  // a throw out of the destructor would terminate the run
    CHECK(fake.call_count("close_camera") == 1);
}

TEST_CASE("ToupTek Thermal Switch Driver - fan off goes ahead when the camera cannot report its cooler",
          "[touptek][switch][unit][coverage]") {
    alpacacore::test::FakeToupTekSDK fake;
    fake.cameras.push_back(alpacacore::test::FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One"));
    fake.throw_from.insert("get_tec_enable");
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake);
    driver->set_connected(true);
    REQUIRE(driver->get_switch_name(1) == "Fan");
    driver->set_switch_value(1, 2.0);
    const int reads = fake.call_count("get_tec_enable");
    driver->set_switch_value(1, 0.0);
    CHECK(fake.call_count("get_tec_enable") == reads + 1);
    CHECK(driver->get_switch_value(1) == 0.0);
    driver->set_connected(false);
}

TEST_CASE("ToupTek Thermal Switch Driver - a non-finite or out-of-range value is InvalidValue and writes nothing",
          "[touptek][switch][unit][coverage]") {
    alpacacore::test::FakeToupTekSDK fake;
    fake.cameras.push_back(alpacacore::test::FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One"));
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake);
    driver->set_connected(true);
    REQUIRE(driver->get_switch_name(0) == "DewHeater");  // 0..10
    for (const double value : {std::nan(""), std::numeric_limits<double>::infinity(), -1.0, 11.0}) {
        CAPTURE(value);
        require_alpaca_error([&]() { driver->set_switch_value(0, value); }, alpacacore::AlpacaError::InvalidValue);
    }
    CHECK(fake.call_count("put_heat") == 0);
    driver->set_connected(false);
}

TEST_CASE("ToupTek Thermal Switch Driver - the production camera listing numbers what the SDK enumerates",
          "[touptek][switch][unit][coverage]") {
    // The real ToupTek library: a runner has no camera, a bench may have some, so only the shape is checked.
    const auto listed = alpacacore::vendor::touptek::list_touptek_thermal_cameras();
    for (std::size_t i = 0; i < listed.size(); ++i) {
        CHECK(listed[i].index == static_cast<int>(i));
    }
}

// --- Mutation survivors (#2959) ---

namespace {

alpacacore::test::FakeToupTekSDK make_fake_thermal() {
    alpacacore::test::FakeToupTekSDK fake;
    fake.cameras.push_back(alpacacore::test::FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One"));
    return fake;
}

// Parks the async connect's thread in its first log line, before it reaches set_connected(true).
class ParkConnectTask {
public:
    ParkConnectTask()
        : previous_sink_(alpacacore::logging::get_log_sink()), previous_level_(alpacacore::logging::get_log_level()) {
        alpacacore::logging::set_log_level(alpacacore::logging::LogLevel::Trace);
        alpacacore::logging::set_log_sink([this](alpacacore::logging::LogLevel, std::string_view, std::string_view m) {
            if (m == "run_connection_task: entry connect=true") latch_.block();
        });
    }
    ~ParkConnectTask() { restore(); }
    ParkConnectTask(const ParkConnectTask&) = delete;
    ParkConnectTask& operator=(const ParkConnectTask&) = delete;
    bool wait_entered() { return latch_.wait_entered(); }
    void release() {
        latch_.release();
        restore();
    }

private:
    void restore() {
        alpacacore::logging::set_log_sink(previous_sink_);
        alpacacore::logging::set_log_level(previous_level_);
    }
    alpacacore::test::Latch latch_;
    alpacacore::logging::LogSink previous_sink_;
    alpacacore::logging::LogLevel previous_level_;
};

}  // namespace

// Falsified by: touptek_thermal_switch_driver.cpp:68 `max_fan_speed > 0` becomes `>=` (a fan that cannot spin counts
// as a thermal control) or `<=` (a fan-only camera is listed without one).
TEST_CASE("ToupTek Thermal Switch Driver - the camera picker counts a fan-only camera only when its fan has a speed",
          "[touptek][switch][unit]") {
    alpacacore::test::FakeToupTekSDK fake;
    for (const int speed : {0, 3}) {
        auto info = alpacacore::test::FakeToupTekSDK::default_camera("fan-" + std::to_string(speed), "FanOnly");
        info.supports_heat = false;
        info.max_fan_speed = speed;
        fake.cameras.push_back(info);
    }
    const auto listed = alpacacore::vendor::touptek::list_touptek_thermal_cameras(fake);
    REQUIRE(listed.size() == 2);
    CHECK_FALSE(listed[0].has_thermal);
    CHECK(listed[1].has_thermal);
}

// Falsified by: touptek_thermal_switch_driver.cpp:120 fallback_unique_id() ignoring the serial (no SN-based ID while
// connected), or :208 the disconnect keeping serial_number_ (the SN-based ID outlives the connection).
TEST_CASE("ToupTek Thermal Switch Driver - a connected switch has the serial UniqueID and a disconnect drops it",
          "[touptek][switch][unit]") {
    auto fake = make_fake_thermal();
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake);
    driver->set_connected(true);
    CHECK(driver->get_unique_id() == "TOUPTEK_THERMALSW_SN_FAKESN0001");
    driver->set_connected(false);
    CHECK(driver->get_unique_id() == "TOUPTEK_THERMALSW_0");
}

// Falsified by: touptek_thermal_switch_driver.cpp:146 the disconnect gate's `connected_.load()` replaced with false (a
// sync Disconnect during a no-op connect returns without closing the camera).
TEST_CASE("ToupTek Thermal Switch Driver - a sync Disconnect during an in-flight no-op connect disconnects at once",
          "[touptek][switch][unit]") {
    auto fake = make_fake_thermal();
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    ParkConnectTask parked;
    driver->connect();
    const bool entered = parked.wait_entered();
    driver->set_connected(false);
    const bool connected_after = driver->get_connected();
    parked.release();
    REQUIRE(entered);
    CHECK_FALSE(connected_after);
    CHECK(fake.physical_closes == 1);

    REQUIRE(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }));
    CHECK_FALSE(driver->get_connected());  // the recorded Disconnect also stops the connect task
}

// Falsified by: touptek_thermal_switch_driver.cpp:149 the connect gate's `connected_.load()` replaced with true (a
// connect that a newer Disconnect superseded still opens the camera).
TEST_CASE("ToupTek Thermal Switch Driver - a sync Disconnect before an async connect runs keeps the camera closed",
          "[touptek][switch][unit]") {
    auto fake = make_fake_thermal();
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake);

    ParkConnectTask parked;
    driver->connect();
    const bool entered = parked.wait_entered();
    driver->set_connected(false);  // recorded against the in-flight connect, returns at once
    parked.release();
    REQUIRE(entered);

    REQUIRE(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }));
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.call_count("open_camera_by_id") == 0);
}

// Falsified by: touptek_thermal_switch_driver.cpp:149 the connect gate's `connected_.load()` replaced with false (a
// no-op connect on a connected switch consumes the Disconnect recorded against it, so the task tail never runs it).
TEST_CASE("ToupTek Thermal Switch Driver - an async Disconnect during an in-flight no-op connect still disconnects",
          "[touptek][switch][unit]") {
    auto fake = make_fake_thermal();
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake);
    driver->set_connected(true);
    REQUIRE(driver->get_connected());

    ParkConnectTask parked;
    driver->connect();
    const bool entered = parked.wait_entered();
    driver->disconnect();  // recorded against the in-flight connect
    parked.release();
    REQUIRE(entered);

    REQUIRE(alpacacore::test::wait_until([&] { return !driver->get_connecting(); }));
    CHECK_FALSE(driver->get_connected());
    CHECK(fake.physical_closes == 1);
}

// Falsified by: touptek_thermal_switch_driver.cpp:502 `heat_max > 0` becomes `>=` (a heater with no levels is listed),
// :512 `max_fan_speed > 0` becomes `>=` (a fan that cannot spin is listed), or :184 the probed element count stored as
// 0 (a disconnected MaxSwitch falls back to 3).
TEST_CASE("ToupTek Thermal Switch Driver - a zero heater maximum or a zero fan speed drops that element",
          "[touptek][switch][unit]") {
    auto no_heat = make_fake_thermal();
    no_heat.heat_max = 0;
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, no_heat);
    driver->set_connected(true);
    CHECK(driver->get_max_switch() == 2);
    CHECK(driver->get_switch_name(0) == "Fan");
    driver->set_connected(false);
    CHECK(driver->get_max_switch() == 2);  // the probed count, not the worst-case 3

    auto no_fan = make_fake_thermal();
    no_fan.cameras[0].max_fan_speed = 0;
    auto driver2 = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, no_fan);
    driver2->set_connected(true);
    CHECK(driver2->get_max_switch() == 2);
    CHECK(driver2->get_switch_name(1) == "TailLight");
    driver2->set_connected(false);
}

// Falsified by: touptek_thermal_switch_driver.cpp:249 `value > min_value` becomes `>=` (a heater at 0 reads on) or
// `<=` (a heater above 0 reads off).
TEST_CASE("ToupTek Thermal Switch Driver - GetSwitch is on only above the element minimum", "[touptek][switch][unit]") {
    auto fake = make_fake_thermal();
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake);
    driver->set_connected(true);
    REQUIRE(driver->get_switch_name(0) == "DewHeater");
    CHECK_FALSE(driver->get_switch(0));  // the fake's heater starts at 0
    driver->set_switch_value(0, 5.0);
    CHECK(driver->get_switch(0));
    driver->set_connected(false);
}

// Falsified by: touptek_thermal_switch_driver.cpp:253, :365, :374, :383 or :389 dropping validate_switch_id() (a bad
// id while disconnected is NotConnected, not InvalidValue), or :396 dropping ensure_connected() (a disconnected
// SwitchStep answers 1).
TEST_CASE(
    "ToupTek Thermal Switch Driver - a disconnected switch answers a bad id with InvalidValue before NotConnected",
    "[touptek][switch][unit]") {
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0);
    REQUIRE_FALSE(driver->get_connected());
    require_alpaca_error([&]() { driver->set_switch(3, true); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_switch_name(3, "x"); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { (void)driver->get_switch_description(3); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { (void)driver->get_min_switch_value(3); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { (void)driver->get_max_switch_value(3); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { (void)driver->get_switch_step(0); }, alpacacore::AlpacaError::NotConnected);
}

// Falsified by: touptek_thermal_switch_driver.cpp:323 `value_long != 0` becomes `==` (the tail light is written the
// opposite way), or :527 the tail light's kind set to a value no write case handles (the write is dropped).
TEST_CASE("ToupTek Thermal Switch Driver - the tail light turns off and on", "[touptek][switch][unit]") {
    auto fake = make_fake_thermal();
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake);
    driver->set_connected(true);
    REQUIRE(driver->get_switch_name(2) == "TailLight");
    REQUIRE(driver->get_switch_value(2) == 1.0);  // the fake's tail light starts on
    driver->set_switch_value(2, 0.0);
    CHECK(fake.call_count("put_taillight") == 1);
    CHECK(driver->get_switch_value(2) == 0.0);
    driver->set_switch(2, true);
    CHECK(driver->get_switch_value(2) == 1.0);
    driver->set_connected(false);
}

// A write resolved against one element and sent after a reconnect replaced it is refused, and nothing reaches the
// SDK control; the reconnect runs in the gap between the resolution and the I/O lock, so no timing decides it (#3502).
TEST_CASE("ToupTek Thermal Switch Driver - a write whose element a reconnect replaced is refused and sends nothing",
          "[touptek][switch][unit]") {
    auto fake = make_fake_thermal();
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake);
    driver->set_connected(true);
    REQUIRE(driver->get_max_switch_value(0) == 10.0);  // the heater, resolved at its first model's maximum
    bool fired = false;
    alpacacore::vendor::touptek::seams_for_testing(*driver).write_gap.set([&] {
        if (std::exchange(fired, true)) return;  // once
        driver->set_connected(false);
        fake.heat_max = 20;  // the camera now answers another heater range
        driver->set_connected(true);
    });
    const int puts = fake.call_count("put_heat");
    require_alpaca_error([&] { driver->set_switch_value(0, 10.0); }, alpacacore::AlpacaError::NotConnected);
    CHECK(fake.call_count("put_heat") == puts);
    CHECK(driver->get_connected());
    CHECK(driver->get_max_switch_value(0) == 20.0);
    alpacacore::vendor::touptek::seams_for_testing(*driver).write_gap.set(nullptr);
    driver->set_connected(false);
}

// A write that passed its connected check and then loses the element list to a Disconnect is refused as NotConnected
// and sends nothing to the SDK (the Disconnect clears the elements without the I/O lock, so it can land in that gap).
// The write is parked in the seam after the check; the Disconnect clears the state before the write resumes.
// Falsified by: touptek_thermal_switch_driver.cpp:341-344 (the element check block that throws NotConnected) removed
// (the write then reaches put_heat and put_fan after the elements were cleared).
TEST_CASE("ToupTek Thermal Switch Driver - a write that loses its elements to a Disconnect is NotConnected",
          "[touptek][switch][unit][coverage]") {
    for (const int id : {0, 1}) {
        auto fake = make_fake_thermal();
        auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake);
        driver->set_connected(true);
        REQUIRE(driver->get_max_switch() >= 2);
        alpacacore::test::Latch gate;
        alpacacore::vendor::touptek::seams_for_testing(*driver).after_connected_check.set([&] { gate.block(); });

        auto writer = std::async(std::launch::async, [&] {
            return alpacacore::test::worker_code_of([&] { driver->set_switch_value(id, 1.0); });
        });
        const bool parked = gate.wait_entered();  // the write holds the I/O lock, past the connected check
        auto disconnect = std::async(std::launch::async, [&] { driver->set_connected(false); });
        // The serial is cleared under the same mutex_ hold as the elements (Connected drops before it), so once the
        // unique id falls back to the device number the elements are gone.
        const bool cleared =
            alpacacore::test::wait_until([&] { return driver->get_unique_id() == "TOUPTEK_THERMALSW_0"; });
        gate.release();

        CHECK(writer.get() == alpacacore::AlpacaError::NotConnected);
        disconnect.get();
        alpacacore::vendor::touptek::seams_for_testing(*driver).after_connected_check.set(nullptr);
        REQUIRE(parked);
        REQUIRE(cleared);
        CHECK(fake.call_count("put_heat") == 0);
        CHECK(fake.call_count("put_fan") == 0);
        CHECK(fake.physical_closes == 1);
    }
}

#ifdef ALPACACORE_ENABLE_REMOTEALPACA
TEST_CASE("ToupTek Thermal Switch Driver - the test seams refuse another vendor's driver",
          "[touptek][switch][unit][test-seams]") {
    alpacacore::vendor::remotealpaca::RemoteDeviceConfig config;
    config.host = "127.0.0.1";
    config.port = 11111;
    auto other = alpacacore::vendor::remotealpaca::create_remotealpaca_switch(0, config);
    CHECK_THROWS_AS(alpacacore::vendor::touptek::seams_for_testing(*other), std::bad_cast);
}
#endif

// Issue #3922. Falsified by: touptek_thermal_switch_driver.cpp set_switch_value() checking the connection before the
// value.
TEST_CASE("ToupTek Thermal Switch Driver - a value that is not finite is InvalidValue while disconnected",
          "[touptek][switch][unit]") {
    alpacacore::test::FakeToupTekSDK fake;
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake);
    require_alpaca_error([&]() { driver->set_switch_value(0, std::nan("")); }, alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_switch_value(0, 5.0); }, alpacacore::AlpacaError::NotConnected);
}

// Issue #3922: the newer Disconnect wins, and of a lost link it still drops the reason (decision 0009 rule 5).
// Falsified by: async_connectable.h consume_pending_disconnect() clearing pending_disconnect_ on every call.
TEST_CASE("ToupTek Thermal Switch Driver - a Disconnect that overtakes a lost switch's Connect clears the loss (#3922)",
          "[touptek][switch][unit][link][issue3922]") {
    alpacacore::test::FakeTaskClock clock;  // first: it and the SDK outlive the driver
    alpacacore::test::FakeToupTekSDK fake;
    fake.cameras.push_back(alpacacore::test::FakeToupTekSDK::default_camera("fake-cam-0", "FakeCam One"));
    auto driver = alpacacore::vendor::touptek::create_touptek_thermal_switch(0, 0, fake, clock);
    driver->set_connected(true);
    fake.throw_from.insert("get_heat");
    for (int i = 0; i < 3; ++i) {  // the third failed read latches the fault
        CHECK_THROWS(driver->get_switch_value(0));
    }
    clock.advance(alpacacore::util::kLinkStalenessBound);
    require_alpaca_error([&] { (void)driver->get_switch_value(0); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE_FALSE(driver->get_link_fault().empty());
    const int closes = fake.call_count("close_camera");

    alpacacore::test::disconnect_overtakes_connect(*driver);
    CHECK(driver->get_link_fault().empty());
    CHECK(fake.call_count("close_camera") == closes);
}
