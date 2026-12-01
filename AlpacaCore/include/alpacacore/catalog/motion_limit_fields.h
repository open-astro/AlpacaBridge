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

// The per-device MoveAxis cap and sync bound of every mount driver that uses the motion guards (#2642). Each vendor's
// telescope field list adds both fields, and its factory calls apply_motion_limit_settings(). The ranges are the
// util/motion_policy.h ones: the catalog refuses a value outside them from the API (never clamped) and drops a saved
// one to the default with a warning. No vendor header here: the vendor field headers include this one.

#include <alpacacore/catalog/schema.h>
#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/util/motion_policy.h>

#include <chrono>
#include <cstdint>

// Designated initializers of Field<T> leave most members defaulted on purpose.
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#endif

namespace alpacacore::catalog {

inline const Field<std::int64_t> kMoveAxisTimeLimitField{
    .key = "moveAxisTimeLimitSeconds",
    .default_value = std::chrono::seconds(util::kMaxMoveAxisDuration).count(),
    .min = std::chrono::seconds(util::kMoveAxisDurationMin).count(),
    .max = std::chrono::seconds(util::kMoveAxisDurationMax).count()};
inline const Field<double> kSyncOffsetLimitField{.key = "maxSyncOffsetDegrees",
                                                 .default_value = util::kMaxSyncOffsetDegrees,
                                                 .min = util::kSyncOffsetMinDegrees,
                                                 .max = util::kSyncOffsetMaxDegrees};

/// Injects the saved MoveAxis cap and sync bound; an unset key keeps the default. Throws the validator's
/// InvalidValue for a value the catalog did not range-check (a caller that skipped normalize).
inline void apply_motion_limit_settings(TelescopeDriver& telescope, const DeviceConfig& config) {
    telescope.set_move_axis_time_limit(
        util::validate_move_axis_time_limit(static_cast<double>(config.get(kMoveAxisTimeLimitField))));
    telescope.set_max_sync_offset_degrees(util::validate_max_sync_offset_degrees(config.get(kSyncOffsetLimitField)));
}

}  // namespace alpacacore::catalog

#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
