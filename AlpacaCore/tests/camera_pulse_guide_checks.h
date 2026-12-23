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

#include <alpacacore/alpaca_defs.h>
#include <alpacacore/camera_driver.h>

#include "catch2_compat.h"
#include "driver_rig.h"

namespace alpacacore::test {

// Check the same portless camera before and after connection. Leave it connected for vendor-specific SDK checks.
inline void check_portless_camera_pulse_guide(CameraDriver& camera) {
    REQUIRE_FALSE(camera.get_connected());
    for (bool connected : {false, true}) {
        CAPTURE(connected);
        if (connected) camera.set_connected(true);
        const auto pulse = [&](int direction, int duration) {
            return error_code_of([&] { camera.pulse_guide(direction, duration); });
        };
        CHECK(pulse(-1, 1) == AlpacaError::InvalidValue);
        CHECK(pulse(4, 1) == AlpacaError::InvalidValue);
        CHECK(pulse(0, -1) == AlpacaError::InvalidValue);
        CHECK(pulse(0, 0) == AlpacaError::InvalidValue);
        CHECK(pulse(0, kDefaultMaxPulseGuideMs + 1) == AlpacaError::InvalidValue);
        const int expected = connected ? AlpacaError::NotImplemented : AlpacaError::NotConnected;
        CHECK(pulse(0, 1) == expected);
        CHECK(pulse(3, kDefaultMaxPulseGuideMs) == expected);
    }
}

// #3922: ICameraV4 has IsPulseGuiding raise PropertyNotImplemented where CanPulseGuide is false, never answer false.
// NotConnected comes first, and DeviceState leaves the property out. Leaves the camera disconnected.
inline void check_is_pulse_guiding_without_port(CameraDriver& camera) {
    const auto code = [&] { return error_code_of([&] { (void)camera.get_is_pulse_guiding(); }); };
    REQUIRE(camera.get_connected() == false);
    CHECK(code() == AlpacaError::NotConnected);
    camera.set_connected(true);
    REQUIRE(camera.get_connected());
    REQUIRE(camera.get_can_pulse_guide() == false);
    CHECK(code() == AlpacaError::PropertyNotImplemented);
    const auto state = camera.get_device_state();
    CHECK(state.size() > 0);
    for (const auto& entry : state) CHECK(entry.name != "IsPulseGuiding");
    camera.set_connected(false);
    CHECK(code() == AlpacaError::NotConnected);
}

}  // namespace alpacacore::test
