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
// number needs an opened handle, so Serial stays empty. Compiled into alpacacore_touptek and, with the wrapper, into
// alpacacore_touptek_c_api_tests, so it includes only the SDK seam.

#include <alpacacore/vendor/touptek/touptek_sdk_wrapper.h>

#include "../../catalog/builtin_descriptors.h"

namespace alpacacore::catalog {

void register_touptek_camera_lister(DeviceCatalog& catalog, vendor::touptek::ToupTekSDK& sdk) {
    catalog.add_camera_lister("touptek", [&sdk] {
        std::vector<AttachedCamera> cameras;
        for (const auto& found : sdk.enumerate_cameras()) {
            cameras.push_back({found.index, found.name, "", /*serial_unread=*/true});
        }
        return cameras;
    });
}

}  // namespace alpacacore::catalog
