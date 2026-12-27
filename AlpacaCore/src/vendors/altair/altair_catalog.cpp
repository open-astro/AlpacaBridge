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

// The Altair camera factory. Construction runs one enumeration (a failure is
// logged), nothing is opened until connect. This file
// (unlike altair_schema.cpp) is compiled only under ALPACACORE_ENABLE_ALTAIR,
// and is not in the layering gate's catalog file set (only *_schema.cpp is),
// so the vendor header here is fine.

#include <alpacacore/vendor/altair/altair_camera_driver.h>
#include <alpacacore/vendor/altair/altair_sdk_wrapper.h>

#include <memory>

#include "../../catalog/builtin_descriptors.h"
#include "../touptek/camera_binding_config.h"
#include "altair_fields.h"

namespace alpacacore::catalog {

void register_altair_camera_factory(DeviceCatalog& catalog, vendor::touptek::ToupTekSDK& sdk) {
    Factory factory;
    factory.key = DeviceKey{"altair", DeviceType::Camera};
    // A bind factory for BindContext::learned_at_connect: the first connect stores the camera's serial.
    factory.bind = [&sdk, claims = std::make_shared<vendor::touptek::ToupCameraClaims>()](
                       const DeviceConfig& config, int device_number, const BindContext& context) {
        BindResult result;
        result.driver = vendor::altair::create_altair_camera(
            device_number,
            toup_camera_binding(config, static_cast<int>(config.get(kAltairCameraIndex)), claims, context), sdk);
        return result;
    };
    catalog.add(std::move(factory));
}

void register_altair_factory(DeviceCatalog& catalog) {
    register_altair_camera_factory(catalog, vendor::altair::AltairSDKWrapper::instance());
}

}  // namespace alpacacore::catalog
