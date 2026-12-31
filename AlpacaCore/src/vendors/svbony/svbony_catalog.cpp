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

// The SVBONY camera factory. Registration is hardware-free (the SDK
// is touched at connect). This file (unlike svbony_schema.cpp) is compiled
// only under ALPACACORE_ENABLE_SVBONY, so the vendor header here is fine.

#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/svbony/svbony_sdk_wrapper.h>

#include <algorithm>
#include <utility>

#include "../../catalog/builtin_descriptors.h"
#include "svbony_camera_binding.h"
#include "svbony_fields.h"

namespace alpacacore::catalog {

void register_svbony_camera_factory(DeviceCatalog& catalog, vendor::svbony::SVBSDK& sdk) {
    Factory factory;
    factory.key = DeviceKey{"svbony", DeviceType::Camera};
    factory.bind = [&sdk, claims = std::make_shared<util::CameraClaims>()](const DeviceConfig& config, int number,
                                                                           const BindContext& context) {
        BindResult result;
        vendor::svbony::CameraBinding binding;
        binding.claims = claims;
        binding.serial = config.get(kSvbonySerial);
        if (!binding.serial.empty()) {
            const bool duplicate = std::any_of(context.peers.begin(), context.peers.end(), [&](const PeerEntry& peer) {
                return peer.device_number != number && peer.config.get(kSvbonySerial) == binding.serial;
            });
            // A peer snapshot can predate another concurrent save. Reserve atomically too. During an
            // edit the replaced driver retains its own ticket until the router commits or rolls back.
            using Mode = util::CameraClaims::Mode;
            const auto mode = context.source == Source::Persisted ? Mode::FromDisk : Mode::Exclusive;
            binding.reservation = claims->reserve(number, binding.serial, context.replaces_device_number, mode);
            if (!binding.reservation || (duplicate && context.source == Source::Api)) {
                result.rejection = "Invalid value for serialNumber: another SVBONY camera already uses it";
                return result;
            }
            if (context.source == Source::Persisted && binding.reservation->blocked()) {
                result.warnings.emplace_back("Duplicate SVBONY serialNumber. Edit one entry before connecting both.");
                ALPACA_LOG_WARN("SVBONY", result.warnings.back());
            }
            binding.name = config.get(kSvbonyName);
        }
        if (context.learned_at_connect) {
            binding.store = [store = context.learned_at_connect](const std::string& serial_number,
                                                                 const std::string& name) {
                DeviceConfig learned;
                learned.set(kSvbonySerial.key, serial_number);
                learned.set(kSvbonyName.key, name);
                store(learned);
            };
        }
        result.driver = vendor::svbony::create_svbony_camera(number, static_cast<int>(config.get(kSvbonyCameraIndex)),
                                                             sdk, std::move(binding));
        return result;
    };
    catalog.add(std::move(factory));
}

void register_svbony_factory(DeviceCatalog& catalog) {
    register_svbony_camera_factory(catalog, vendor::svbony::SVBSDKWrapper::instance());
}

}  // namespace alpacacore::catalog
