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

// The PrimaLuceLab factories, compiled only under ALPACACORE_ENABLE_PRIMALUCELAB. The auto-detect path scans at
// connect (create_*_by_index), never here (#659).

#include <alpacacore/vendor/primalucelab/primalucelab_alto_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_alto_link.h>
#include <alpacacore/vendor/primalucelab/primalucelab_ecco_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_focuser_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_giotto_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_protocol_wrapper.h>
#include <alpacacore/vendor/primalucelab/primalucelab_rotator_driver.h>

#include <limits>
#include <string>

#include "../../catalog/builtin_descriptors.h"
#include "primalucelab_fields.h"

namespace alpacacore::catalog {

namespace {

bool explicit_port(const DeviceConfig& config) {
    return config.get(kPrimaLuceConnectionType) == "serial" && !config.get(kPrimaLucePortPath).empty();
}

int unit_index(const DeviceConfig& config) {
    const auto index = config.get(kPrimaLuceIndex);
    if (index < 0 || index > std::numeric_limits<int>::max()) {
        throw AlpacaException("primaluceIndex must be from 0 to 2147483647.", AlpacaError::InvalidValue);
    }
    return static_cast<int>(index);
}

}  // namespace

void register_primalucelab_factory(DeviceCatalog& catalog) {
    Factory focuser;
    focuser.key = DeviceKey{"primalucelab", DeviceType::Focuser};
    focuser.create = [](const DeviceConfig& config, int device_number) -> std::unique_ptr<AlpacaDriver> {
        if (explicit_port(config)) {
            return vendor::primalucelab::create_primalucelab_focuser(device_number, config.get(kPrimaLucePortPath));
        }
        return vendor::primalucelab::create_primalucelab_focuser_by_index(device_number, unit_index(config));
    };
    catalog.add(std::move(focuser));

    Factory rotator;
    rotator.key = DeviceKey{"primalucelab", DeviceType::Rotator};
    rotator.create = [](const DeviceConfig& config, int device_number) -> std::unique_ptr<AlpacaDriver> {
        if (explicit_port(config)) {
            return vendor::primalucelab::create_primalucelab_rotator(device_number, config.get(kPrimaLucePortPath));
        }
        return vendor::primalucelab::create_primalucelab_rotator_by_index(device_number, unit_index(config));
    };
    catalog.add(std::move(rotator));

    Factory ecco;
    ecco.key = DeviceKey{"primalucelab", DeviceType::ObservingConditions};
    ecco.create = [](const DeviceConfig& config, int device_number) -> std::unique_ptr<AlpacaDriver> {
        if (explicit_port(config)) {
            return vendor::primalucelab::create_primalucelab_ecco(device_number, config.get(kPrimaLucePortPath));
        }
        return vendor::primalucelab::create_primalucelab_ecco_by_index(device_number, unit_index(config));
    };
    catalog.add(std::move(ecco));

    // The ALTO and the GIOTTO are each their own unit on their own port: primaluceIndex counts units of the model
    // primaluceCoverModel names, not focusers. An unknown model is refused by the schema's allowed values.
    Factory cover;
    cover.key = DeviceKey{"primalucelab", DeviceType::CoverCalibrator};
    cover.create = [](const DeviceConfig& config, int device_number) -> std::unique_ptr<AlpacaDriver> {
        if (config.get(kPrimaLuceCoverModel) == "giotto") {
            if (explicit_port(config)) {
                return vendor::primalucelab::create_primalucelab_giotto(device_number, config.get(kPrimaLucePortPath));
            }
            return vendor::primalucelab::create_primalucelab_giotto_by_index(device_number, unit_index(config));
        }
        if (explicit_port(config)) {
            return vendor::primalucelab::create_primalucelab_alto(device_number, config.get(kPrimaLucePortPath));
        }
        return vendor::primalucelab::create_primalucelab_alto_by_index(device_number, unit_index(config));
    };
    catalog.add(std::move(cover));

    catalog.add_usb_serial_identity(
        {DeviceKey{"primalucelab", DeviceType::Focuser}, vendor::primalucelab::primalucelab_usb_tokens(), {}});
    catalog.add_usb_serial_identity(
        {DeviceKey{"primalucelab", DeviceType::Rotator}, vendor::primalucelab::primalucelab_usb_tokens(), {}});
    catalog.add_usb_serial_identity(
        {DeviceKey{"primalucelab", DeviceType::ObservingConditions}, vendor::primalucelab::ecco_usb_tokens(), {}});
    // One identity per entry: the ALTO's tokens, which the GIOTTO scan filters on too (the same Silicon Labs
    // CP2102N bridge), so the listing and both scans read one list.
    catalog.add_usb_serial_identity({DeviceKey{"primalucelab", DeviceType::CoverCalibrator},
                                     vendor::primalucelab::primalucelab_alto_usb_tokens(),
                                     {}});
}

}  // namespace alpacacore::catalog
