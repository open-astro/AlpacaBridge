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

// The SVBONY camera, SV241 power box and SV242 focuser schemas. No vendor header: compiles in every build
// (including vendors-OFF), so `available` in GET /management/v1/devicecatalog
// reflects only whether a factory is registered.

#include "../../catalog/builtin_descriptors.h"
#include "svbony_fields.h"
#include "svbony_identity_text.h"

namespace alpacacore::catalog {

namespace {
NormalizeResult check_identity(NormalizeResult result, Source source) {
    // A pinned camera ignores its index. Avoid forcing an index edit that would clear the pin.
    if (source == Source::Persisted && !result.config.get(kSvbonySerial).empty() &&
        result.config.get(kSvbonyCameraIndex) == kSvbonyCameraIndex.invalid_saved_value)
        result.config.set(kSvbonyCameraIndex.key, kSvbonyCameraIndex.default_value);
    for (const auto* field : {&kSvbonySerial, &kSvbonyName}) {
        if (vendor::svbony::valid_identity_text(result.config.get(*field))) continue;
        const auto message =
            std::string("Invalid value for ") + field->key + ": expected up to 32 printable ASCII bytes";
        if (source == Source::Api) {
            result.rejection = message;
            return result;
        }
        result.warnings.push_back(message);
        // Only a label can be dropped. Keep a malformed serial unmatched so Connect never falls back to an index.
        if (field == &kSvbonyName) result.config.erase(field->key);
    }
    return result;
}
}  // namespace

void register_svbony_schema(DeviceCatalog& catalog) {
    Schema schema;
    schema.key = DeviceKey{"svbony", DeviceType::Camera};
    schema.display_name = "SVBONY Camera";
    schema.build_option = "ALPACACORE_ENABLE_SVBONY";
    schema.fields = svbony_camera_fields();
    schema.normalize = [](const DeviceConfig& config, Source source) {
        return check_identity(NormalizeResult{config, {}, {}}, source);
    };
    catalog.add(std::move(schema));

    // The SV241 power box: its own build option, as it needs no SDK.
    Schema sv241;
    sv241.key = DeviceKey{"svbony", DeviceType::Switch};
    sv241.display_name = "SVBONY SV241 Pro Power Box";
    sv241.build_option = "ALPACACORE_ENABLE_SVBONY_POWER";
    sv241.fields = svbony_sv241_fields();
    catalog.add(std::move(sv241));

    // The SV242 focuser: its own build option too, for the same reason.
    Schema sv242;
    sv242.key = DeviceKey{"svbony", DeviceType::Focuser};
    sv242.display_name = "SVBONY SV242 Focuser";
    sv242.build_option = "ALPACACORE_ENABLE_SVBONY_FOCUSER";
    sv242.fields = svbony_sv242_fields();
    catalog.add(std::move(sv242));
}

}  // namespace alpacacore::catalog
