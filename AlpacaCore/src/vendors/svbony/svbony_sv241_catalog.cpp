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

// The SVBONY SV241 power box factory, compiled only under ALPACACORE_ENABLE_SVBONY_POWER. The auto-detect path scans
// at connect (create_svbony_sv241_switch_by_index), never here (#659).

#include <alpacacore/vendor/svbony/svbony_sv241_switch_driver.h>

#include "../../catalog/builtin_descriptors.h"
#include "svbony_fields.h"

namespace alpacacore::catalog {

void register_svbony_power_factory(DeviceCatalog& catalog) {
    Factory factory;
    factory.key = DeviceKey{"svbony", DeviceType::Switch};
    factory.create = [](const DeviceConfig& config, int device_number) -> std::unique_ptr<AlpacaDriver> {
        // A serial entry with no port saved falls back to auto-detect, as the PrimaLuceLab entries do: the driver's
        // explicit-port factory refuses an empty port when it is built, which is at registration, not at Connect.
        if (config.get(kSvbonySv241ConnectionType) == "serial" && !config.get(kSvbonySv241PortPath).empty()) {
            return vendor::svbony::create_svbony_sv241_switch(device_number, config.get(kSvbonySv241PortPath));
        }
        return vendor::svbony::create_svbony_sv241_switch_by_index(device_number,
                                                                   static_cast<int>(config.get(kSvbonySv241Index)));
    };
    catalog.add(std::move(factory));
    catalog.add_usb_serial_identity({DeviceKey{"svbony", DeviceType::Switch}, vendor::svbony::sv241_usb_tokens(), {}});
}

}  // namespace alpacacore::catalog
