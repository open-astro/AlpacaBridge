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

// The Alnitak factory. The auto-detect path scans at connect (create_*_by_index), never here (#659).

#include <alpacacore/vendor/alnitak/alnitak_covercalibrator_driver.h>
#include <alpacacore/vendor/alnitak/alnitak_protocol_wrapper.h>

#include <memory>
#include <utility>

#include "../../catalog/builtin_descriptors.h"
#include "alnitak_fields.h"

namespace alpacacore::catalog {

void register_alnitak_factory(DeviceCatalog& catalog) {
    Factory panel;
    panel.key = DeviceKey{"alnitak", DeviceType::CoverCalibrator};
    panel.create = [](const DeviceConfig& config, int device_number) -> std::unique_ptr<AlpacaDriver> {
        if (config.get(kAlnitakConnectionType) == "serial") {
            // The connect refuses the empty port of a saved entry.
            return vendor::alnitak::create_alnitak_covercalibrator(device_number, config.get(kAlnitakPortPath));
        }
        return vendor::alnitak::create_alnitak_covercalibrator_by_index(
            device_number, static_cast<int>(config.get(kAlnitakPanelIndex)));
    };
    catalog.add(std::move(panel));

    catalog.add_usb_serial_identity(
        {DeviceKey{"alnitak", DeviceType::CoverCalibrator}, vendor::alnitak::alnitak_usb_tokens(), {}});
}

}  // namespace alpacacore::catalog
