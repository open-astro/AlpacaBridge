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

// The camera lister behind GET /management/v1/attachedcameras?vendor=playerone (#2313). It reads
// POAGetCameraProperties only, which needs no open (PlayerOneCamera.h), so a listing is safe while a Player One camera
// is connected or exposing. Compiled into alpacacore_playerone and, with the wrapper, into
// alpacacore_playerone_c_api_tests, so it includes only the SDK seam.

#include <alpacacore/vendor/playerone/playerone_sdk_wrapper.h>

#include <cstddef>

#include "../../catalog/builtin_descriptors.h"
#include "camera_identity_text.h"

namespace alpacacore::catalog {

void register_playerone_camera_lister(DeviceCatalog& catalog, vendor::playerone::PlayerOneSDK& sdk) {
    const auto list = [&sdk] {
        // Preserve positions in the driver listing even if a malformed serial cannot be offered.
        const auto found = sdk.enumerate_cameras();
        std::vector<AttachedCamera> cameras;
        for (std::size_t i = 0; i < found.size(); ++i) {
            if (found[i].index != static_cast<int>(i)) break;  // an unreadable slot shifted the remaining cameras
            if (!vendor::playerone::valid_identity_text(found[i].serial_number) ||
                vendor::playerone::ambiguous_camera_serial(found, found[i].serial_number))
                continue;
            cameras.push_back(
                {static_cast<int>(i), vendor::playerone::camera_identity_name(found[i].name), found[i].serial_number});
        }
        return cameras;
    };
    catalog.add_camera_lister("playerone", list, {.unpinned = UnpinnedCamera::ByIndex, .alternate_vendor = "ioptron"});
}

}  // namespace alpacacore::catalog
