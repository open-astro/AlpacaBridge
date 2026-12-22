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

#pragma once

// The checks of a cached thermal reading through an exposure (issue #3924), run on a ToupTek and on an Altair camera:
// both brands use one driver, and each brand has its own test executable for the SDK wrappers.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/camera_driver.h>

#include <algorithm>
#include <chrono>
#include <string>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_task_clock.h"
#include "fake_touptek_sdk.h"

namespace alpacacore::test {

inline bool in_device_state(const CameraDriver& driver, const std::string& name) {
    const auto state = driver.get_device_state();
    return std::any_of(state.begin(), state.end(), [&name](const auto& item) { return item.name == name; });
}

inline int thermal_calls(FakeToupTekSDK& fake) {
    return fake.call_count("get_temperature_deciC") + fake.call_count("get_tec_voltage_deciV") +
           fake.call_count("get_tec_voltage_max_deciV");
}

// `driver` is not connected and `fake` has one cooled camera.
inline void check_thermal_readings_through_an_exposure(CameraDriver& driver, FakeToupTekSDK& fake,
                                                       FakeTaskClock& clock) {
    using std::chrono::seconds;
    const auto unavailable = [&](auto getter) {
        try {
            (void)getter();
        } catch (const AlpacaException& e) {
            CHECK(e.error_code() == AlpacaError::InvalidOperation);
            CHECK(e.is_asked_too_early());  // logged at DEBUG: clients poll the temperature
            return;
        }
        FAIL_CHECK("an old reading was served");
    };
    const auto temperature = [&] { return driver.get_ccd_temperature(); };
    const auto power = [&] { return driver.get_cooler_power(); };

    fake.deliver_frame = true;
    fake.tec_voltage_deciV = fake.tec_voltage_max_deciV / 2;
    REQUIRE(connect_and_park(driver, clock, seconds(5)));  // the poller took the first readings and waits
    fake.hold_wait_image(true);
    driver.start_exposure(600.0, true);
    REQUIRE(wait_until([&] { return fake.call_count("trigger") >= 1; }));
    const int calls = thermal_calls(fake);

    clock.advance(seconds(10));  // the reading is exactly at the limit
    REQUIRE(clock.wait_for_woken_settled(seconds(5)));
    CHECK(temperature() == Catch::Approx(21.0));
    CHECK(power() == Catch::Approx(50.0));
    CHECK(in_device_state(driver, "CCDTemperature"));
    CHECK(in_device_state(driver, "CoolerPower"));

    clock.advance(std::chrono::milliseconds(1));
    unavailable(temperature);
    unavailable(power);
    CHECK_FALSE(in_device_state(driver, "CCDTemperature"));
    CHECK_FALSE(in_device_state(driver, "CoolerPower"));
    CHECK(in_device_state(driver, "CameraState"));

    clock.advance(seconds(500));
    REQUIRE(clock.wait_for_woken_settled(seconds(5)));
    unavailable(temperature);
    unavailable(power);
    CHECK(driver.get_camera_state() == CameraState::Exposing);
    CHECK(thermal_calls(fake) == calls);  // the whole exposure made no thermal SDK call

    fake.temperature_deciC = -53;
    fake.tec_voltage_deciV = fake.tec_voltage_max_deciV;
    fake.release_wait_image();
    // The body publishes the image just before it returns; the camera is read again once it has returned.
    REQUIRE(wait_until([&] { return error_code_of(temperature) == 0; }));
    CHECK(driver.get_image_ready());
    CHECK(temperature() == Catch::Approx(-5.3));
    CHECK(power() == Catch::Approx(100.0));
    CHECK(in_device_state(driver, "CCDTemperature"));
    CHECK(in_device_state(driver, "CoolerPower"));
    CHECK(thermal_calls(fake) > calls);
    driver.set_connected(false);
}

}  // namespace alpacacore::test
