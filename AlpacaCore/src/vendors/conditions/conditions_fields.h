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

// Conditions safety monitor catalog field declarations, shared by conditions_schema.cpp (no vendor
// header, compiled in every build) and conditions_catalog.cpp (the factory). The two device fields
// are ObservingConditions device numbers on this bridge, not enumeration indexes.

#include <alpacacore/catalog/device_catalog.h>

#include <cstdint>
#include <vector>

#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#endif

namespace alpacacore::catalog {

inline const Field<std::int64_t> kConditionsWeatherDevice{
    .key = "weatherDevice", .default_value = 0, .min = 0, .max = 999};
inline const Field<std::int64_t> kConditionsCloudDevice{
    .key = "cloudDevice", .default_value = -1, .min = -1, .max = 999};
inline const Field<double> kConditionsMaxCloudCover{
    .key = "maxCloudCover", .default_value = 50.0, .min = 0.0, .max = 100.0};
inline const Field<double> kConditionsMaxWindSpeed{
    .key = "maxWindSpeed", .default_value = 10.0, .min = 0.0, .max = 60.0};
inline const Field<double> kConditionsMaxWindGust{.key = "maxWindGust", .default_value = 15.0, .min = 0.0, .max = 80.0};
inline const Field<double> kConditionsMaxHumidity{
    .key = "maxHumidity", .default_value = 95.0, .min = 0.0, .max = 100.0};
inline const Field<std::int64_t> kConditionsHoldOffMinutes{
    .key = "holdOffMinutes", .default_value = 15, .min = 0, .max = 240};
inline const Field<std::int64_t> kConditionsMaxWeatherAgeMinutes{
    .key = "maxWeatherAgeMinutes", .default_value = 30, .min = 1, .max = 240};
inline const Field<std::int64_t> kConditionsMaxCloudAgeMinutes{
    .key = "maxCloudAgeMinutes", .default_value = 15, .min = 1, .max = 240};
inline const Field<std::int64_t> kConditionsPollIntervalSeconds{
    .key = "pollIntervalSeconds", .default_value = 30, .min = 5, .max = 600};

inline const std::vector<FieldRef>& conditions_safetymonitor_fields() {
    static const std::vector<FieldRef> fields{
        kConditionsWeatherDevice.ref(),      kConditionsCloudDevice.ref(),          kConditionsMaxCloudCover.ref(),
        kConditionsMaxWindSpeed.ref(),       kConditionsMaxWindGust.ref(),          kConditionsMaxHumidity.ref(),
        kConditionsHoldOffMinutes.ref(),     kConditionsMaxWeatherAgeMinutes.ref(), kConditionsMaxCloudAgeMinutes.ref(),
        kConditionsPollIntervalSeconds.ref()};
    return fields;
}

}  // namespace alpacacore::catalog

#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
