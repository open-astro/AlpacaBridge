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
#include <alpacacore/vendor/svbony/svbony_camera_driver.h>

#include <functional>
#include <memory>
#include <string>

namespace alpacacore::vendor::svbony {

struct CameraBinding {
    std::string name;
    std::shared_ptr<util::CameraClaims> claims;
    std::string serial;
    std::shared_ptr<const util::CameraClaim> reservation;
    std::function<void(const std::string&, const std::string&)> store;
};

std::unique_ptr<CameraDriver> create_svbony_camera(int number, int index, SVBSDK& sdk, CameraBinding binding);

}  // namespace alpacacore::vendor::svbony
