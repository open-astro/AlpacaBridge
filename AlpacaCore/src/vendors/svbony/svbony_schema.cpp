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

namespace alpacacore::catalog {

void register_svbony_schema(DeviceCatalog& catalog) {
    Schema schema;
    schema.key = DeviceKey{"svbony", DeviceType::Camera};
    schema.display_name = "SVBONY Camera";
    schema.build_option = "ALPACACORE_ENABLE_SVBONY";
    schema.fields = svbony_camera_fields();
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
