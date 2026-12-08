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

// The PrimaLuceLab schema. No vendor header: compiles in every build, so GET /management/v1/devicecatalog reports
// `available` only when the factory is built.

#include "../../catalog/builtin_descriptors.h"
#include "primalucelab_fields.h"

namespace alpacacore::catalog {

void register_primalucelab_schema(DeviceCatalog& catalog) {
    // One vendor entry ("PrimaLuceLab"): the two devices one focuser unit carries (the focuser, and the ARCO rotator
    // plugged into it), and the ECCO2 environmental module, the ALTO cover motor and the GIOTTO flat panel, each on
    // its own USB port. The ALTO and the GIOTTO share the CoverCalibrator entry; primaluceCoverModel picks one.
    struct Device {
        DeviceType type;
        const char* display_name;
    } devices[] = {{DeviceType::Focuser, "PrimaLuceLab Focuser (ESATTO, SESTO SENSO 3)"},
                   {DeviceType::Rotator, "PrimaLuceLab ARCO Rotator"},
                   {DeviceType::ObservingConditions, "PrimaLuceLab ECCO2 Environmental Sensor"},
                   {DeviceType::CoverCalibrator, "PrimaLuceLab ALTO Cover Motor / GIOTTO Flat Panel"}};
    for (const auto& device : devices) {
        Schema schema;
        schema.key = DeviceKey{"primalucelab", device.type};
        schema.display_name = device.display_name;
        schema.build_option = "ALPACACORE_ENABLE_PRIMALUCELAB";
        schema.fields = device.type == DeviceType::CoverCalibrator ? primalucelab_covercalibrator_fields()
                                                                   : primalucelab_fields();
        catalog.add(std::move(schema));
    }
}

}  // namespace alpacacore::catalog
