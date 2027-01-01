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

// The Alnitak schema. No vendor header: compiles in every build, so
// GET /management/v1/devicecatalog reports `available` only when the factory is built.

#include <string>

#include "../../catalog/builtin_descriptors.h"
#include "alnitak_fields.h"

namespace alpacacore::catalog {

void register_alnitak_schema(DeviceCatalog& catalog) {
    Schema schema;
    schema.key = DeviceKey{"alnitak", DeviceType::CoverCalibrator};
    schema.display_name = "Alnitak Flat Panel (ArduinoFlatBox, Flip-Flat, Flat-Man)";
    schema.build_option = "ALPACACORE_ENABLE_ALNITAK";
    schema.fields = alnitak_covercalibrator_fields();
    schema.normalize = [](const DeviceConfig& in, Source source) {
        NormalizeResult result;
        result.config = in;
        // Never a silent fallback to the scan, which can restart other Arduino boards.
        std::string type = in.get(kAlnitakConnectionType);
        if (type != "" && type != "auto" && type != "serial") {
            if (source == Source::Api) {
                result.rejection = "Invalid connection type. Use 'auto' or 'serial'.";
                return result;
            }
            result.warnings.push_back("saved config has connectionType \"" + type +
                                      "\", which is not one this driver knows; treating it as \"serial\" so the "
                                      "connect uses the port path and never scans");
            type = "serial";
            result.config.set(kAlnitakConnectionType.key, type);
        }
        if (type == "serial" && in.get(kAlnitakPortPath).empty()) {
            const std::string fault = "portPath is required when connectionType is 'serial' (or use 'auto').";
            // A rejected saved config loses the "serial" set above; a warned one keeps it, and the connect refuses it.
            if (source == Source::Api) {
                result.rejection = fault;
            } else {
                result.warnings.push_back(fault);
            }
        }
        return result;
    };
    catalog.add(std::move(schema));
}

}  // namespace alpacacore::catalog
