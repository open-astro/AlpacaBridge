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

#include <alpacacore/util/camera_claims.h>
#include <alpacacore/vendor/playerone/playerone_camera_driver.h>

#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace alpacacore::vendor::playerone {

struct CameraBinding {
    int index = 0;
    std::string serial;
    std::string name;
    std::shared_ptr<util::CameraClaims> claims;
    std::shared_ptr<const util::CameraClaim> claim;
    std::function<void(const std::string&, const std::string&)> store;
    bool unsaved = false;

    std::shared_ptr<const util::CameraClaim> reserve(int number, const std::string& selected) const;
    void remember(std::shared_ptr<const util::CameraClaim> held, const PlayerOneCameraInfo& camera);
    PlayerOneCameraInfo select(const std::vector<PlayerOneCameraInfo>& cameras) const;
};

std::unique_ptr<CameraDriver> create_playerone_camera(int device_number, CameraBinding binding, PlayerOneSDK& sdk);

}  // namespace alpacacore::vendor::playerone
