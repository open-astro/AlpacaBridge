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

// The Jackery factories (SafetyMonitor and Switch of one Explorer power station). Hardware-free: a factory checks the
// configuration and builds the driver; the Bluetooth scan and connect happen at the client's Connect. Compiled only
// under ALPACACORE_ENABLE_JACKERY (unlike jackery_schema.cpp), so the vendor headers are fine here.

#include <alpacacore/vendor/jackery/jackery_config.h>
#include <alpacacore/vendor/jackery/jackery_safetymonitor_driver.h>
#include <alpacacore/vendor/jackery/jackery_switch_driver.h>

#include "../../catalog/builtin_descriptors.h"
#include "jackery_fields.h"

namespace alpacacore::catalog {

namespace {

vendor::jackery::JackeryConfig jackery_config_of(const DeviceConfig& config) {
    if (const auto refusal = jackery_refusal(config)) throw AlpacaException(*refusal, AlpacaError::InvalidValue);
    return vendor::jackery::JackeryConfig{config.get(kJackerySerialNumber), config.get(kJackeryUnsafeBelowPercent),
                                          config.get(kJackeryHysteresisPercent)};
}

std::unique_ptr<AlpacaDriver> create_safetymonitor(const DeviceConfig& config, int device_number) {
    return vendor::jackery::create_jackery_safetymonitor(device_number, jackery_config_of(config));
}

std::unique_ptr<AlpacaDriver> create_switch(const DeviceConfig& config, int device_number) {
    return vendor::jackery::create_jackery_switch(device_number, jackery_config_of(config));
}

}  // namespace

void register_jackery_factory(DeviceCatalog& catalog) {
    Factory safetymonitor;
    safetymonitor.key = DeviceKey{"jackery", DeviceType::SafetyMonitor};
    safetymonitor.create = create_safetymonitor;
    catalog.add(std::move(safetymonitor));

    Factory gauges;
    gauges.key = DeviceKey{"jackery", DeviceType::Switch};
    gauges.create = create_switch;
    catalog.add(std::move(gauges));
}

}  // namespace alpacacore::catalog
