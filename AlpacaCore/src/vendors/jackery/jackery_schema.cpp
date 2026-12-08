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

// The Jackery schemas: one Explorer power station offers a SafetyMonitor and a Switch (the iFR loop shape in
// ioptron_schema.cpp). No vendor header: compiles in every build (including vendors-OFF), so `available` in
// GET /management/v1/devicecatalog reflects only whether a factory is registered. No bind(): the two devices of
// one unit meet at Connect in the JackeryLink registry, keyed by serial.

#include <optional>
#include <string_view>
#include <utility>

#include "../../catalog/builtin_descriptors.h"
#include "jackery_fields.h"

namespace alpacacore::catalog {

namespace {

constexpr std::string_view kJackeryBuildOption = "ALPACACORE_ENABLE_JACKERY";

// The config with its serial upper-cased: the registry key and the advert's case.
DeviceConfig with_upper_serial(DeviceConfig config) {
    config.set(kJackerySerialNumber.key, vendor::jackery::jackery_serial_upper(config.get(kJackerySerialNumber)));
    return config;
}

// The full config with the serial upper-cased, or the shared refusal.
NormalizeResult normalize_jackery(const DeviceConfig& in, Source) {
    if (auto refusal = jackery_refusal(in)) return {.config = in, .warnings = {}, .rejection = std::move(refusal)};
    return {.config = with_upper_serial(in), .warnings = {}, .rejection = std::nullopt};
}

}  // namespace

void register_jackery_schema(DeviceCatalog& catalog) {
    const struct {
        DeviceType type;
        std::string_view display_name;
        const std::vector<FieldRef>& fields;
    } devices[] = {{DeviceType::SafetyMonitor, "Jackery Explorer Safety Monitor", jackery_safetymonitor_fields()},
                   {DeviceType::Switch, "Jackery Explorer Power Gauges", jackery_switch_fields()}};
    for (const auto& device : devices) {
        Schema schema;
        schema.key = DeviceKey{"jackery", device.type};
        schema.display_name = device.display_name;
        schema.build_option = kJackeryBuildOption;
        schema.fields = device.fields;
        schema.normalize = normalize_jackery;
        catalog.add(std::move(schema));
    }
}

}  // namespace alpacacore::catalog
