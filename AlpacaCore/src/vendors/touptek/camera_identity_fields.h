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

// The fields that bind a ToupTek-family camera, or its thermal switch, to one physical camera, and their check
// (issue #4124). Shared by the ToupTek and Altair descriptors. No vendor header, as touptek_fields.h.

#include <alpacacore/catalog/device_catalog.h>

#include <string>

#include "camera_identity_text.h"

#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#endif

namespace alpacacore::catalog {

// The camera's own serial number. It wins over cameraIndex, whose order can change between boots and SDK versions.
// Learned at the first connect when absent.
inline const Field<std::string> kToupCameraSerial{.key = "serialNumber", .default_value = ""};
// The model name learned with it: names the device before a connect, and is tried first in the search.
inline const Field<std::string> kToupCameraName{.key = "cameraName", .default_value = ""};

// Refuses an identity text no camera can have when it comes from the API; a saved one is dropped, so the entry stays
// listed and learns it again. `result` is a parameter, not a local, so the function has no line that only an
// exception reaches (#2892).
inline NormalizeResult check_toup_camera_identity(NormalizeResult result, Source source) {
    const std::string serial = result.config.get(kToupCameraSerial);
    const std::string name = result.config.get(kToupCameraName);
    const auto refuse = [&result, source](const char* key) {
        if (source == Source::Api) {
            if (!result.rejection) result.rejection = std::string("Invalid value for ") + key;
            return;
        }
        result.warnings.push_back(std::string(key) + " is not one a camera can have");
        result.config.erase(key);
    };
    if (!serial.empty() && !vendor::touptek::toup_serial_names_a_camera(serial)) refuse(kToupCameraSerial.key);
    if (!vendor::touptek::toup_camera_name_valid(name)) refuse(kToupCameraName.key);
    return result;
}

inline NormalizeResult normalize_toup_camera(const DeviceConfig& in, Source source) {
    return check_toup_camera_identity(NormalizeResult{in, {}, {}}, source);
}

}  // namespace alpacacore::catalog

#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
