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

// Allsky camera catalog field declarations, shared by allsky_schema.cpp (no vendor header,
// compiled in every build) and allsky_catalog.cpp (the factory).

#include <alpacacore/catalog/device_catalog.h>

#include <cstdint>
#include <string>
#include <vector>

#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#endif

namespace alpacacore::catalog {

// The latest frame the camera publishes (http or https), e.g. https://example.org/allsky/image.jpg.
inline const Field<std::string> kAllskyImageUrl{.key = "imageUrl", .default_value = "", .required = true};
inline const Field<double> kAllskyLatitude{.key = "latitude", .default_value = 0.0, .min = -90.0, .max = 90.0};
inline const Field<double> kAllskyLongitude{.key = "longitude", .default_value = 0.0, .min = -180.0, .max = 180.0};
inline const Field<std::int64_t> kAllskyClearSkyStars{
    .key = "clearSkyStars", .default_value = 200, .min = 10, .max = 5000};
inline const Field<double> kAllskyRoiCenterX{.key = "roiCenterX", .default_value = 0.47, .min = 0.0, .max = 1.0};
inline const Field<double> kAllskyRoiCenterY{.key = "roiCenterY", .default_value = 0.50, .min = 0.0, .max = 1.0};
inline const Field<double> kAllskyRoiRadius{.key = "roiRadius", .default_value = 0.36, .min = 0.05, .max = 1.0};
inline const Field<std::int64_t> kAllskyPollIntervalSeconds{
    .key = "pollIntervalSeconds", .default_value = 60, .min = 30, .max = 3600};
// One image download may take this long: a frame is several MB, a slow link needs minutes for it.
inline const Field<std::int64_t> kAllskyTimeoutSeconds{
    .key = "timeoutSeconds", .default_value = 60, .min = 5, .max = 600};

inline const std::vector<FieldRef>& allsky_observingconditions_fields() {
    static const std::vector<FieldRef> fields{
        kAllskyImageUrl.ref(),      kAllskyLatitude.ref(),   kAllskyLongitude.ref(), kAllskyClearSkyStars.ref(),
        kAllskyRoiCenterX.ref(),    kAllskyRoiCenterY.ref(), kAllskyRoiRadius.ref(), kAllskyPollIntervalSeconds.ref(),
        kAllskyTimeoutSeconds.ref()};
    return fields;
}

}  // namespace alpacacore::catalog

#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
