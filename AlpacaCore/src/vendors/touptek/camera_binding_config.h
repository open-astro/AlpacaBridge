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

// Builds a camera driver's binding from its config entry (issue #4124). For the ToupTek and Altair catalog files.

#include <alpacacore/catalog/schema.h>
#include <alpacacore/vendor/touptek/touptek_camera_driver.h>

#include <memory>
#include <string>
#include <utility>

#include "camera_identity_fields.h"

namespace alpacacore::catalog {

// `binding` is a parameter, not a local, so the function has no line that only an exception reaches (#2892).
inline vendor::touptek::ToupCameraBinding toup_camera_binding(const DeviceConfig& config, int camera_index,
                                                              std::shared_ptr<vendor::touptek::ToupCameraClaims> claims,
                                                              const BindContext& context,
                                                              vendor::touptek::ToupCameraBinding binding = {}) {
    binding.camera_index = camera_index;
    binding.serial = config.get(kToupCameraSerial);
    binding.camera_name = config.get(kToupCameraName);
    binding.claims = std::move(claims);
    if (context.learned_at_connect) {
        binding.on_identity_learned = [store = context.learned_at_connect](const std::string& serial,
                                                                           const std::string& camera_name) {
            DeviceConfig learned;
            learned.set(kToupCameraSerial.key, serial);
            learned.set(kToupCameraName.key, camera_name);
            store(learned);
        };
    }
    return binding;
}

}  // namespace alpacacore::catalog
