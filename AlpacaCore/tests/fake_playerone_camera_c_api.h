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

#include <PlayerOneCamera.h>

#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <string_view>
#include <vector>

namespace alpacacore::test::fake_playerone_camera_c {

struct Control {
    POAConfigAttributes attributes{};
    POAConfigValue value{};
    POABool automatic = POA_FALSE;
};

struct Camera {
    POACameraProperties properties{};
    std::vector<Control> controls;
    // false: the cable is out. As on the rig (Uranus-C PRO, SDK 3.11.0, issue #3639), POAGetConfig keeps answering
    // the last values with POA_OK and POA_TEMPERATURE with -300 until POAGetCameraCount re-enumerates; from then on
    // (`forgotten`) every call with the camera's id fails POA_ERROR_INVALID_ID. Every other per-device call on a pulled
    // camera fails POA_ERROR_DEVICE_NOT_FOUND (not observed on hardware).
    bool listed = true;
    bool forgotten = false;
    bool open = false;
    // The camera was pulled and plugged in again with no call between: the open from before answers POA_TEMPERATURE
    // with -300 and every other call with POA_OK (rig, Ceres 462M, issue #3688) until it is closed.
    bool stale_open = false;
    bool initialized = false;
    bool exposing = false;
    POABool single_frame = POA_FALSE;
    int sensor_modes = 0;
    int start_x = 0;
    int start_y = 0;
    int width = 0;
    int height = 0;
    int bin = 1;
    POAImgFormat format = POA_RAW8;
    std::vector<std::uint8_t> frame;

    void finish_exposure(std::vector<std::uint8_t> pixels);
};

struct Call {
    std::string_view function;
    int argument;
};

struct State {
    std::vector<Camera> cameras;
    std::vector<Call> calls;
    std::map<std::string_view, std::deque<POAErrors>> failures;
    const char* sdk_version = "3.10.0";
    int api_version = 20200202;

    void fail_next(std::string_view function, POAErrors error);
    [[nodiscard]] std::size_t count(std::string_view function) const;
};

State& state();
void reset();

}  // namespace alpacacore::test::fake_playerone_camera_c
