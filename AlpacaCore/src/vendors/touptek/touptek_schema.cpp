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

// The ToupTek schemas (camera, AAF focuser, AFW filter wheel, switch). No vendor
// header: compiles in every build (including vendors-OFF), so `available` in
// GET /management/v1/devicecatalog reflects only whether a factory is
// registered. One switch descriptor serves both backends and branches on
// switchType, as the router arm did; its refusals live in touptek_fields.h so
// the factory throws the same text.

#include <alpacacore/util/thermal_camera_choice.h>

#include <functional>
#include <string>

#include "../../catalog/builtin_descriptors.h"
#include "touptek_fields.h"

namespace alpacacore::catalog {

namespace {

constexpr std::string_view kTouptekBuildOption = "ALPACACORE_ENABLE_TOUPTEK";

void add_schema(DeviceCatalog& catalog, DeviceType type, std::string_view display_name,
                const std::vector<FieldRef>& fields,
                std::function<NormalizeResult(const DeviceConfig&, Source)> normalize = nullptr) {
    Schema schema;
    schema.key = DeviceKey{"touptek", type};
    schema.display_name = display_name;
    schema.build_option = kTouptekBuildOption;
    schema.fields = fields;
    schema.normalize = std::move(normalize);
    catalog.add(std::move(schema));
}

// The thermal switch's cameraIndex rule, applied to a copy of the config. `result` is a parameter, not a local, so
// the caller owns its cleanup if a write throws: the function has no line that only an exception reaches (#2892).
NormalizeResult refuse_touptek_switch(NormalizeResult result, Source source) {
    if (auto refusal = touptek_switch_refusal(result.config)) result.rejection = std::move(refusal);
    if (!result.rejection && result.config.get(kTouptekSwitchType) == "thermal" &&
        result.config.get(kTouptekThermalCameraIndex) < util::kAutoThermalCamera) {
        if (source == Source::Api) {
            result.rejection = "cameraIndex must be -1 (Auto) or a camera index";
        } else {
            result.warnings.emplace_back("cameraIndex below -1 loads as Auto");
        }
    }
    return result;
}

NormalizeResult normalize_touptek_switch(const DeviceConfig& in, Source source) {
    return refuse_touptek_switch(check_toup_camera_identity(NormalizeResult{in, {}, {}}, source), source);
}

}  // namespace

void register_touptek_schema(DeviceCatalog& catalog) {
    add_schema(catalog, DeviceType::Camera, "ToupTek Camera", touptek_camera_fields(), normalize_toup_camera);
    add_schema(catalog, DeviceType::Focuser, "ToupTek AAF Focuser", touptek_focuser_fields());
    add_schema(catalog, DeviceType::FilterWheel, "ToupTek AFW Filter Wheel", touptek_filterwheel_fields());
    add_schema(catalog, DeviceType::Switch, "ToupTek Switch", touptek_switch_fields(), normalize_touptek_switch);
}

}  // namespace alpacacore::catalog
