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

// The SVBONY SV242 focuser factory, compiled only under ALPACACORE_ENABLE_SVBONY_FOCUSER.

#include <alpacacore/vendor/svbony/svbony_sv242_focuser_driver.h>
#include <alpacacore/vendor/svbony/svbony_sv242_protocol_wrapper.h>

#include "../../catalog/builtin_descriptors.h"
#include "svbony_fields.h"

namespace alpacacore::catalog {

void register_svbony_focuser_factory(DeviceCatalog& catalog) {
    Factory factory;
    factory.key = DeviceKey{"svbony", DeviceType::Focuser};
    factory.create = [](const DeviceConfig& config, int device_number) -> std::unique_ptr<AlpacaDriver> {
        // A serial entry saved with no port falls back to auto-detect, as the SV241's does.
        const std::string port = config.get(kSvbonySv242PortPath);
        if (config.get(kSvbonySv242ConnectionType) == "serial" && !port.empty()) {
            return vendor::svbony::create_svbony_sv242_focuser(device_number, port);
        }
        return vendor::svbony::create_svbony_sv242_focuser_by_index(device_number,
                                                                    static_cast<int>(config.get(kSvbonySv242Index)));
    };
    catalog.add(std::move(factory));
    catalog.add_usb_serial_identity({DeviceKey{"svbony", DeviceType::Focuser}, vendor::svbony::sv242_usb_tokens(), {}});
}

}  // namespace alpacacore::catalog
