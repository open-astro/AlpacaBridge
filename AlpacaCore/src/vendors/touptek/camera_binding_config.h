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
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/touptek/touptek_camera_driver.h>

#include <algorithm>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>

#include "camera_identity_fields.h"

namespace alpacacore::catalog {

// One set of connect-time claims per brand. Peers have the same vendor and device type,
// so a thermal switch can still name its camera.
template <typename Create>
auto toup_camera_binder(const Field<std::int64_t>& index, Create create) {
    return [index, create, claims = std::make_shared<vendor::touptek::ToupCameraClaims>()](
               const DeviceConfig& config, int device_number, const BindContext& context) {
        BindResult result;
        vendor::touptek::ToupCameraBinding binding;
        binding.camera_index = static_cast<int>(config.get(index));
        const auto configured_serial = config.get(kToupCameraSerial);
        binding.serial = configured_serial;
        binding.camera_name = config.get(kToupCameraName);
        constexpr auto refusal = "Invalid value for serialNumber: another camera already uses it";
        const int previous_number = context.replaces_device_number.value_or(device_number);
        // A failed entry stays in the snapshot. It cannot displace a working camera at startup
        // or prevent an edit that keeps that camera's own serial.
        const auto duplicate = [&](const PeerEntry& peer) {
            return peer.device_number != device_number && peer.config.get(kToupCameraSerial) == configured_serial;
        };
        if (!configured_serial.empty() && std::any_of(context.peers.begin(), context.peers.end(), duplicate)) {
            const auto owner = claims->owner_number(configured_serial);
            if (context.source == Source::Api && owner != previous_number) {
                result.rejection = refusal;
                return result;
            }
            if (context.source == Source::Persisted && owner) {
                // Forget the model too. It describes the other camera and would bias the next search.
                binding.serial.clear();
                binding.camera_name.clear();
                result.erased = {kToupCameraSerial.key, kToupCameraName.key};
                result.warnings.emplace_back(
                    "Duplicate camera serialNumber cleared. Check the camera index before connecting.");
                ALPACA_LOG_WARN("Camera", "Device " + std::to_string(device_number) + ": " + result.warnings.front());
            }
        }
        binding.claims = claims;
        if (context.learned_at_connect) {
            binding.on_identity_learned = [store = context.learned_at_connect](const std::string& serial,
                                                                               const std::string& camera_name) {
                DeviceConfig learned;
                learned.set(kToupCameraSerial.key, serial);
                learned.set(kToupCameraName.key, camera_name);
                store(learned);
            };
        }
        auto driver = create(device_number, std::move(binding));
        // Concurrent saves can see the same snapshot. Reserve the serial until this driver is destroyed,
        // including when registration rolls back. The old driver keeps its claim until the edit commits.
        if (context.source == Source::Api && !configured_serial.empty() &&
            !claims->claim(driver.get(), configured_serial, previous_number)) {
            result.rejection = refusal;
            return result;
        }
        result.driver = std::move(driver);
        return result;
    };
}

}  // namespace alpacacore::catalog
