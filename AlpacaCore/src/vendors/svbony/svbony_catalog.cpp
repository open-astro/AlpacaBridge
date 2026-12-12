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

// The SVBONY camera factory. create_svbony_camera() is hardware-free (the SDK
// is touched at connect). This file (unlike svbony_schema.cpp) is compiled
// only under ALPACACORE_ENABLE_SVBONY, so the vendor header here is fine.

#include <alpacacore/vendor/svbony/svbony_camera_driver.h>
#include <alpacacore/vendor/svbony/svbony_sdk_wrapper.h>

#include "../../catalog/builtin_descriptors.h"
#include "svbony_fields.h"

namespace alpacacore::catalog {

void register_svbony_camera_factory(DeviceCatalog& catalog, vendor::svbony::SVBSDK& sdk) {
    Factory factory;
    factory.key = DeviceKey{"svbony", DeviceType::Camera};
    factory.create = [&sdk](const DeviceConfig& config, int device_number) {
        return vendor::svbony::create_svbony_camera(device_number, static_cast<int>(config.get(kSvbonyCameraIndex)),
                                                    sdk);
    };
    catalog.add(std::move(factory));
}

void register_svbony_factory(DeviceCatalog& catalog) {
    register_svbony_camera_factory(catalog, vendor::svbony::SVBSDKWrapper::instance());
}

}  // namespace alpacacore::catalog
