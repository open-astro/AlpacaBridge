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

// Mull survivors of #3274 in the ZWO dew heater switch (zwo_switch_driver.cpp), over FakeDewHeaterSdk and a
// FakeTaskClock (decision 0005: the read TTL and the staleness bound are stepped, never slept).

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/thermal_camera_choice.h>
#include <alpacacore/vendor/zwo/zwo_switch_driver.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_task_clock.h"
#include "fake_zwo_sdk.h"
#include "zwo_mutation_helpers.h"

namespace {

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::test::error_code_of;
using alpacacore::test::FakeTaskClock;
using alpacacore::test::require_alpaca_error;
using alpacacore::test::wait_until;
using FakeDew = alpacacore::test::FakeDewHeaterSdk;
namespace zwo = alpacacore::vendor::zwo;

zwo::ZWOCameraInfo dew_camera(int id, int slot, const std::string& name) {
    zwo::ZWOCameraInfo cam;
    cam.camera_id = id;
    cam.slot_index = slot;
    cam.name = name;
    return cam;
}

// Latches the heater read fault, then loses the link to it past the staleness bound.
void lose_heater_to_staleness(alpacacore::SwitchDriver& driver, FakeDew& sdk, FakeTaskClock& clock) {
    REQUIRE(driver.get_switch_value(0) == 40.0);
    alpacacore::test::zwo::lose_link_to_staleness(driver, sdk, clock, [&] { (void)driver.get_switch_value(0); });
}

}  // namespace

TEST_CASE("ZWO Dew Heater Switch Driver - every member refuses switch 1 as InvalidValue, connected or not",
          "[zwo][mutation][switch][unit]") {
    FakeTaskClock clock;
    FakeDew sdk;
    auto driver = zwo::create_zwo_dew_heater_switch(0, 3, sdk, clock);
    for (const bool connected : {false, true}) {
        CAPTURE(connected);
        driver->set_connected(connected);
        require_alpaca_error([&] { (void)driver->get_can_write(1); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { (void)driver->get_can_async(1); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { driver->set_switch(1, true); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { driver->set_async(1, true); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { driver->set_switch_value(1, 1.0); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { driver->set_async_value(1, 1.0); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { driver->set_switch_name(1, "x"); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { (void)driver->get_switch_description(1); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { (void)driver->get_min_switch_value(1); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { (void)driver->get_max_switch_value(1); }, AlpacaError::InvalidValue);
        require_alpaca_error([&] { (void)driver->get_switch_step(1); }, AlpacaError::InvalidValue);
    }
}

TEST_CASE("ZWO Dew Heater Switch Driver - the static members of switch 0 are NotConnected while disconnected",
          "[zwo][mutation][switch][unit]") {
    FakeDew sdk;
    auto driver = zwo::create_zwo_dew_heater_switch(0, 3, sdk);
    require_alpaca_error([&] { (void)driver->get_can_async(0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_state_change_complete(0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_switch_name(0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { driver->set_switch_name(0, "x"); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_switch_description(0); }, AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_switch_step(0); }, AlpacaError::NotConnected);
}

TEST_CASE("ZWO Dew Heater Switch Driver - a heater at 0 reads off, and on writes the maximum",
          "[zwo][mutation][switch][unit]") {
    FakeTaskClock clock;
    FakeDew sdk;
    sdk.heater = 0;
    auto driver = zwo::create_zwo_dew_heater_switch(0, 3, sdk, clock);
    driver->set_connected(true);
    CHECK_FALSE(driver->get_switch(0));
    driver->set_switch(0, true);
    CHECK(sdk.heater.load() == 100);
    driver->set_switch_value(0, 0.0);  // the minimum is a value, not out of range
    CHECK(sdk.heater.load() == 0);
}

TEST_CASE("ZWO Dew Heater Switch Driver - a staleness loss names the camera, its serial and the bound",
          "[zwo][mutation][switch][unit][link]") {
    FakeTaskClock clock;
    FakeDew sdk;
    sdk.info_name.emplace("ZWO ASI2600MC Pro");
    sdk.serial_by_id = {{3, std::string("AB\x01 C\x7f")}};
    auto driver = zwo::create_zwo_dew_heater_switch(0, 3, sdk, clock);
    driver->set_connected(true);
    lose_heater_to_staleness(*driver, sdk, clock);
    CHECK(driver->get_link_fault().rfind(
              "ZWO dew heater on ZWO ASI2600MC Pro AB? C?: the heater did not answer for 30 s", 0) == 0);
}

TEST_CASE("ZWO Dew Heater Switch Driver - a staleness loss of a camera with no serial names the camera only",
          "[zwo][mutation][switch][unit][link]") {
    FakeTaskClock clock;
    FakeDew sdk;
    sdk.info_name.emplace("ZWO ASI2600MC Pro");
    sdk.serial_by_id = {{3, ""}};
    auto driver = zwo::create_zwo_dew_heater_switch(0, 3, sdk, clock);
    driver->set_connected(true);
    lose_heater_to_staleness(*driver, sdk, clock);
    CHECK(driver->get_link_fault().rfind("ZWO dew heater on ZWO ASI2600MC Pro: the heater", 0) == 0);
}

TEST_CASE("ZWO Dew Heater Switch Driver - an id binding reconnects to its id; an index binding forgets its camera",
          "[zwo][mutation][switch][unit]") {
    FakeDew sdk;
    sdk.cameras = {dew_camera(3, 0, "ZWO ASI2600MC Pro")};
    auto by_id = zwo::create_zwo_dew_heater_switch(0, 3, sdk);
    by_id->set_connected(true);
    by_id->set_connected(false);
    by_id->set_connected(true);
    CHECK(by_id->get_connected());

    auto by_index = zwo::create_zwo_dew_heater_switch_by_index(4, 0, sdk);
    by_index->set_connected(true);
    CHECK(by_index->get_name() == "ZWO ASI2600MC Pro Dew Heater");
    CHECK(by_index->get_unique_id() == "ZWO_DEW_SN_FAKE1");
    by_index->set_connected(false);
    CHECK(by_index->get_name() == "ZWO Dew Heater");
    CHECK(by_index->get_unique_id() == "ZWO_DEW_4");
}

TEST_CASE("ZWO Dew Heater Switch Driver - the Name comes from the listing, else stays unnamed",
          "[zwo][mutation][switch][unit]") {
    {
        FakeDew sdk;  // no info name: get_camera_info_by_id fails
        sdk.cameras = {dew_camera(3, 0, "ZWO ASI2600MC Pro")};
        auto by_index = zwo::create_zwo_dew_heater_switch_by_index(0, 0, sdk);
        by_index->set_connected(true);
        CHECK(by_index->get_name() == "ZWO ASI2600MC Pro Dew Heater");
    }
    {
        FakeDew sdk;
        auto by_id = zwo::create_zwo_dew_heater_switch(0, 3, sdk);
        by_id->set_connected(true);
        CHECK(by_id->get_name() == "ZWO Dew Heater");
    }
    {
        FakeDew sdk;
        sdk.cameras = {dew_camera(3, 0, "ZWO ASI2600MC Pro")};
        sdk.info_name.emplace("");  // the info read answers, with no name: the listed name stays
        auto by_index = zwo::create_zwo_dew_heater_switch_by_index(0, 0, sdk);
        by_index->set_connected(true);
        CHECK(by_index->get_name() == "ZWO ASI2600MC Pro Dew Heater");
    }
}

TEST_CASE("ZWO Dew Heater Switch Driver - a binding refusal with no unreadable slot ends at its sentence",
          "[zwo][mutation][switch][unit]") {
    FakeDew sdk;
    sdk.cameras = {dew_camera(3, 0, "ZWO ASI2600MC Pro")};
    auto driver = zwo::create_zwo_dew_heater_switch_by_index(0, 5, sdk);
    std::string message;
    CHECK(error_code_of([&] { driver->set_connected(true); }, &message) == AlpacaError::InvalidValue);
    REQUIRE_FALSE(message.empty());
    CHECK(message.back() == '.');
}

TEST_CASE("ZWO Dew Heater Switch Driver - an id camera missing from the listing is refused at index -1",
          "[zwo][mutation][switch][unit]") {
    FakeDew sdk;
    sdk.info_name.emplace("ZWO ASI120MM Mini");
    sdk.heater_by_id = {{3, false}};
    auto driver = zwo::create_zwo_dew_heater_switch(0, 3, sdk);
    std::string message;
    CHECK(error_code_of([&] { driver->set_connected(true); }, &message) == AlpacaError::NotImplemented);
    CHECK(message.rfind("Camera index -1 is the ZWO ASI120MM Mini", 0) == 0);
}

TEST_CASE("ZWO Dew Heater Switch Driver - destroying a driver after an async Connect joins its connection thread",
          "[zwo][mutation][switch][unit]") {
    std::atomic<int> closes{0};
    FakeDew sdk;
    sdk.before_call = [&](const std::string& call) {
        if (call == "close") ++closes;
    };
    auto driver = zwo::create_zwo_dew_heater_switch(0, 3, sdk);
    driver->connect();
    REQUIRE(wait_until([&] { return !driver->get_connecting(); }));
    REQUIRE(driver->get_connected());
    CHECK(closes == 0);
    driver.reset();
    CHECK(closes == 1);
}
