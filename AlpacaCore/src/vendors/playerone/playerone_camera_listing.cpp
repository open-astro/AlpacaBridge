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

namespace alpacacore::catalog {

void register_playerone_camera_lister(DeviceCatalog& catalog, vendor::playerone::PlayerOneSDK& sdk) {
    catalog.add_camera_lister("playerone",
                              [&sdk] {
                                  // Index is the position cameraIndex selects (the driver's cameras[cameraIndex]), not
                                  // the SDK slot: the wrapper skips a slot it cannot read.
                                  const auto found = sdk.enumerate_cameras();
                                  std::vector<AttachedCamera> cameras;
                                  for (std::size_t i = 0; i < found.size(); ++i) {
                                      cameras.push_back({static_cast<int>(i), found[i].name, found[i].serial_number});
                                  }
                                  return cameras;
                              },
                              {.unpinned = UnpinnedCamera::ByIndex, .alternate_vendor = "ioptron"});
}

}  // namespace alpacacore::catalog
