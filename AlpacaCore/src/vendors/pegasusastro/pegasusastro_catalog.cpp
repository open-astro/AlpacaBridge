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

// The Pegasus Astro factory, compiled only under ALPACACORE_ENABLE_PEGASUSASTRO.
// The auto-detect path scans at connect (create_*_by_index), never here (#659).

#include <alpacacore/vendor/pegasusastro/pegasusastro_falcon_protocol_wrapper.h>
#include <alpacacore/vendor/pegasusastro/pegasusastro_rotator_driver.h>

#include <string>

#include "../../catalog/builtin_descriptors.h"
#include "pegasusastro_fields.h"

namespace alpacacore::catalog {

void register_pegasusastro_factory(DeviceCatalog& catalog) {
    Factory rotator;
    rotator.key = DeviceKey{"pegasusastro", DeviceType::Rotator};
    rotator.create = [](const DeviceConfig& config, int device_number) -> std::unique_ptr<AlpacaDriver> {
        if (config.get(kPegasusAstroConnectionType) == "serial") {
            const std::string port_path = config.get(kPegasusAstroPortPath);
            if (!port_path.empty()) {
                return vendor::pegasusastro::create_pegasusastro_rotator(device_number, port_path);
            }
        }
        return vendor::pegasusastro::create_pegasusastro_rotator_by_index(
            device_number, static_cast<int>(config.get(kPegasusAstroRotatorIndex)));
    };
    catalog.add(std::move(rotator));

    catalog.add_usb_serial_identity(
        {DeviceKey{"pegasusastro", DeviceType::Rotator}, vendor::pegasusastro::falcon_usb_tokens(), {}});
}

}  // namespace alpacacore::catalog
