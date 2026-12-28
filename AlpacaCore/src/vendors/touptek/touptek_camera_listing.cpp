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

// The camera lister behind GET /management/v1/attachedcameras?vendor=touptek (#2313). It reads Toupcam_EnumV2
// only, which opens no camera, so a listing is safe while a ToupTek camera is connected or exposing. The serial
// number needs an open handle, so Serial is set only for a camera a driver here has open, from the value the wrapper
// kept (#4138). A serial that names no camera (one repeated character, #4124) is left out. Compiled into
// alpacacore_touptek and, with the wrapper, into alpacacore_touptek_c_api_tests, so it includes only the SDK seam.

#include <alpacacore/vendor/touptek/touptek_sdk_wrapper.h>

#include <string>
#include <utility>
#include <vector>

#include "../../catalog/builtin_descriptors.h"
#include "camera_identity_text.h"

namespace alpacacore::catalog {

void register_touptek_camera_lister(DeviceCatalog& catalog, vendor::touptek::ToupTekSDK& sdk) {
    catalog.add_camera_lister("touptek", [&sdk] {
        std::vector<AttachedCamera> cameras;
        for (const auto& found : sdk.enumerate_cameras()) {
            std::string serial = sdk.get_open_camera_serial(found.id);
            if (!vendor::touptek::toup_serial_names_a_camera(serial)) serial.clear();
            cameras.push_back({found.index, found.name, std::move(serial), /*serial_needs_open=*/true});
        }
        return cameras;
    });
}

}  // namespace alpacacore::catalog
