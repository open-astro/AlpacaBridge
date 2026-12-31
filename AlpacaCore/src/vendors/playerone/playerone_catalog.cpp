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

// The Player One factories (camera, Phoenix filter wheel, thermal switch).
// Each create_playerone_*() is hardware-free (the SDK is touched at connect).
// This file (unlike playerone_schema.cpp) is compiled only under
// ALPACACORE_ENABLE_PLAYERONE, so the vendor headers here are fine.

#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/playerone/playerone_camera_driver.h>
#include <alpacacore/vendor/playerone/playerone_filterwheel_driver.h>
#include <alpacacore/vendor/playerone/playerone_sdk_wrapper.h>
#include <alpacacore/vendor/playerone/playerone_switch_driver.h>

#include <algorithm>

#include "../../catalog/builtin_descriptors.h"
#include "playerone_camera_binding.h"
#include "playerone_fields.h"

namespace alpacacore::catalog {

void register_playerone_factory(DeviceCatalog& catalog) {
    register_playerone_camera_factories(catalog, vendor::playerone::PlayerOneSDKWrapper::instance());

    Factory wheel;
    wheel.key = DeviceKey{"playerone", DeviceType::FilterWheel};
    wheel.create = [](const DeviceConfig& config, int device_number) -> std::unique_ptr<AlpacaDriver> {
        auto driver = vendor::playerone::create_playerone_filterwheel(
            device_number, static_cast<int>(config.get(kPlayerOneFilterwheelIndex)));
        if (auto names = config.find(kPlayerOneFilterNames)) driver->set_names(*names);
        return driver;
    };
    catalog.add(std::move(wheel));

    Factory sw;
    sw.key = DeviceKey{"playerone", DeviceType::Switch};
    sw.create = [](const DeviceConfig& config, int device_number) -> std::unique_ptr<AlpacaDriver> {
        // The field's range already refuses below -1; clamp as the ZWO and ToupTek factories do.
        return vendor::playerone::create_playerone_switch(
            device_number,
            std::max(static_cast<int>(config.get(kPlayerOneSwitchCameraIndex)), util::kAutoThermalCamera),
            config.get(kPlayerOneSerial));
    };
    catalog.add(std::move(sw));

    catalog.add_thermal_camera_lister("playerone", [] { return vendor::playerone::list_playerone_thermal_cameras(); });
    register_playerone_camera_lister(catalog, vendor::playerone::PlayerOneSDKWrapper::instance());
}

// The iOptron iCAM cameras (e.g. iCAM178M) are rebadged Player One cameras (USB
// VID a0a0; the Player One SDK enumerates them by name), so the ioptron/camera
// descriptor builds the Player One driver. It sits here, not in ioptron_catalog.cpp,
// because it needs only the Player One build, as the router arm it replaces did.
void register_playerone_camera_factories(DeviceCatalog& catalog, vendor::playerone::PlayerOneSDK& sdk) {
    auto claims = std::make_shared<util::CameraClaims>();
    for (const auto* vendor_name : {"playerone", "ioptron"}) {
        Factory camera;
        camera.key = DeviceKey{vendor_name, DeviceType::Camera};
        camera.bind = [&sdk, claims](const DeviceConfig& config, int number, const BindContext& context) {
            BindResult result;
            vendor::playerone::CameraBinding binding;
            binding.index = static_cast<int>(config.get(kPlayerOneCameraIndex));
            binding.serial = config.get(kPlayerOneCameraSerial);
            binding.name = config.get(kPlayerOneCameraName);
            binding.claims = claims;
            if (!binding.serial.empty()) {
                using Mode = util::CameraClaims::Mode;
                const auto mode = context.source == Source::Persisted ? Mode::FromDisk : Mode::Exclusive;
                binding.claim = claims->reserve(number, binding.serial, context.replaces_device_number, mode);
                const auto duplicate = [&](const PeerEntry& peer) {
                    return peer.device_number != number && peer.config.get(kPlayerOneCameraSerial) == binding.serial;
                };
                if (context.source == Source::Api &&
                    (!binding.claim || std::any_of(context.peers.begin(), context.peers.end(), duplicate))) {
                    result.rejection =
                        "Invalid value for serialNumber: another Player One or iCAM camera already uses it";
                    return result;
                }
                if (mode == Mode::FromDisk && binding.claim->blocked()) {
                    result.warnings.emplace_back(
                        "Duplicate camera serialNumber. This camera cannot connect while another entry holds it.");
                    ALPACA_LOG_WARN("PlayerOne", result.warnings.front());
                }
            }
            if (context.learned_at_connect) {
                binding.store = [store = context.learned_at_connect](const std::string& serial,
                                                                     const std::string& name) {
                    DeviceConfig learned;
                    learned.set(kPlayerOneCameraSerial.key, serial);
                    learned.set(kPlayerOneCameraName.key, name);
                    store(learned);
                };
            }
            result.driver = vendor::playerone::create_playerone_camera(number, std::move(binding), sdk);
            return result;
        };
        catalog.add(std::move(camera));
    }
}

}  // namespace alpacacore::catalog
