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

#pragma once

// Jackery catalog field declarations (SafetyMonitor and Switch of one Explorer power station), shared by
// jackery_schema.cpp (no vendor header) and jackery_catalog.cpp (the factory, vendor headers allowed). No vendor
// header here either: the schema file includes this one and compiles in every build (including vendors-OFF).

#include <alpacacore/catalog/device_catalog.h>

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "jackery_serial.h"

// Designated initializers of Field<T> leave most members defaulted on purpose
// (matches AlpacaHTTP/tests/test_catalog_descriptor.h).
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#endif

namespace alpacacore::catalog {

// The 15-character serial on the unit's label (and in its advert): both devices of one unit name the same one and
// share its Bluetooth session. Upper-cased by normalize.
inline const Field<std::string> kJackerySerialNumber{
    .key = "serialNumber", .default_value = "", .role = Role::DeviceId};
// SafetyMonitor only: unsafe below this charge; safe again at unsafeBelowPercent + hysteresisPercent.
inline const Field<std::int64_t> kJackeryUnsafeBelowPercent{.key = "unsafeBelowPercent",
                                                            .default_value = 20,
                                                            .min = vendor::jackery::kUnsafeBelowMin,
                                                            .max = vendor::jackery::kUnsafeBelowMax};
inline const Field<std::int64_t> kJackeryHysteresisPercent{.key = "hysteresisPercent",
                                                           .default_value = 5,
                                                           .min = vendor::jackery::kHysteresisMin,
                                                           .max = vendor::jackery::kHysteresisMax};

inline const std::vector<FieldRef>& jackery_safetymonitor_fields() {
    static const std::vector<FieldRef> fields{kJackerySerialNumber.ref(), kJackeryUnsafeBelowPercent.ref(),
                                              kJackeryHysteresisPercent.ref()};
    return fields;
}

// The Switch reads no threshold.
inline const std::vector<FieldRef>& jackery_switch_fields() {
    static const std::vector<FieldRef> fields{kJackerySerialNumber.ref()};
    return fields;
}

// The refusal normalize reports and both factories throw (as InvalidValue), the same text as
// vendor::jackery::jackery_config_refusal(). A Switch entry carries no thresholds, so their defaults pass.
inline std::optional<std::string> jackery_refusal(const DeviceConfig& config) {
    return vendor::jackery::jackery_settings_refusal(config.get(kJackerySerialNumber),
                                                     config.get(kJackeryUnsafeBelowPercent),
                                                     config.get(kJackeryHysteresisPercent));
}

}  // namespace alpacacore::catalog

#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
