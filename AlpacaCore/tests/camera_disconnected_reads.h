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

// The ICameraV4 properties a camera could answer without its device: the sensor, the frame settings and the readout
// modes. ASCOM asks for NotConnected from each while the camera is disconnected (issue #4019), also during a Connect
// and after a lost link. The Can* capabilities are not in the list: the drivers answer them disconnected.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/camera_driver.h>

#include <functional>
#include <string>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"

namespace alpacacore::test {

struct CameraRead {
    const char* name;
    std::function<void()> read;
};

inline std::vector<CameraRead> camera_static_reads(const CameraDriver& c) {
    return {
        {"SensorName", [&c] { (void)c.get_sensor_name(); }},
        {"SensorType", [&c] { (void)c.get_sensor_type(); }},
        {"CameraXSize", [&c] { (void)c.get_camera_x_size(); }},
        {"CameraYSize", [&c] { (void)c.get_camera_y_size(); }},
        {"PixelSizeX", [&c] { (void)c.get_pixel_size_x(); }},
        {"PixelSizeY", [&c] { (void)c.get_pixel_size_y(); }},
        {"MaxADU", [&c] { (void)c.get_max_adu(); }},
        {"HasShutter", [&c] { (void)c.get_has_shutter(); }},
        {"ExposureResolution", [&c] { (void)c.get_exposure_resolution(); }},
        {"BinX", [&c] { (void)c.get_bin_x(); }},
        {"BinY", [&c] { (void)c.get_bin_y(); }},
        {"MaxBinX", [&c] { (void)c.get_max_bin_x(); }},
        {"MaxBinY", [&c] { (void)c.get_max_bin_y(); }},
        {"NumX", [&c] { (void)c.get_num_x(); }},
        {"NumY", [&c] { (void)c.get_num_y(); }},
        {"StartX", [&c] { (void)c.get_start_x(); }},
        {"StartY", [&c] { (void)c.get_start_y(); }},
        {"ReadoutMode", [&c] { (void)c.get_readout_mode(); }},
        {"ReadoutModes", [&c] { (void)c.get_readout_modes(); }},
    };
}

inline void check_camera_static_reads_not_connected(const CameraDriver& c) {
    for (const auto& r : camera_static_reads(c)) {
        INFO(r.name);
        CHECK(error_code_of(r.read) == AlpacaError::NotConnected);
    }
    // Not served by Alpaca, but a member of the interface; remotealpaca has no value for it once connected.
    INFO("ImageArrayVariant");
    CHECK(error_code_of([&c] { (void)c.get_image_array_variant(); }) == AlpacaError::NotConnected);
}

}  // namespace alpacacore::test
