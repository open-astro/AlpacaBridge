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

// The conditions safety monitor schema. No vendor header: compiles in every build.

#include "../../catalog/builtin_descriptors.h"
#include "conditions_fields.h"

namespace alpacacore::catalog {

void register_conditions_schema(DeviceCatalog& catalog) {
    Schema safety;
    safety.key = DeviceKey{"conditions", DeviceType::SafetyMonitor};
    safety.display_name = "Conditions safety (rules over ObservingConditions devices)";
    safety.build_option = "ALPACACORE_ENABLE_CONDITIONS";
    safety.fields = conditions_safetymonitor_fields();
    catalog.add(std::move(safety));
}

}  // namespace alpacacore::catalog
