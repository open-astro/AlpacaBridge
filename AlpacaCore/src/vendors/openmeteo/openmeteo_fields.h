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

// Open-Meteo catalog field declarations, shared by openmeteo_schema.cpp (no vendor header, compiled in every build) and
// openmeteo_catalog.cpp (the factory). The free API takes no key.

#include <alpacacore/catalog/device_catalog.h>

#include <cstdint>
#include <string>
#include <vector>

#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#endif

namespace alpacacore::catalog {

inline const Field<double> kOpenMeteoLatitude{.key = "latitude", .default_value = 0.0, .min = -90.0, .max = 90.0};

inline const Field<double> kOpenMeteoLongitude{.key = "longitude", .default_value = 0.0, .min = -180.0, .max = 180.0};

// The values change every 15 minutes at most; the default 600 s is 144 calls a day of the free 10,000.
inline const Field<std::int64_t> kOpenMeteoPollIntervalSeconds{
    .key = "pollIntervalSeconds", .default_value = 600, .min = 120, .max = 3600};

inline const Field<std::int64_t> kOpenMeteoTimeoutMs{.key = "timeoutMs", .default_value = 5000, .min = 1, .max = 60000};

inline const std::vector<FieldRef>& openmeteo_observingconditions_fields() {
    static const std::vector<FieldRef> fields{kOpenMeteoLatitude.ref(), kOpenMeteoLongitude.ref(),
                                              kOpenMeteoPollIntervalSeconds.ref(), kOpenMeteoTimeoutMs.ref()};
    return fields;
}

}  // namespace alpacacore::catalog

#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
