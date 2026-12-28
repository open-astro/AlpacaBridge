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

#include <algorithm>
#include <cmath>
#include <optional>

namespace alpacacore::util {

/// The angle a rotator that must not wind its cables turns to for `mechanical`: the one of mechanical + 360 k inside
/// the travel [min, max] nearest `current`, so the rotator never leaves its travel and takes the shorter way when the
/// travel holds two. `current` may be outside the travel. std::nullopt when no such angle is inside it, which cannot
/// happen for finite angles and a travel of a full turn or more.
inline std::optional<double> rotator_angle_within_travel(double mechanical, double current, double min, double max) {
    if (!std::isfinite(mechanical) || !std::isfinite(current) || !std::isfinite(min) || !std::isfinite(max) ||
        max < min) {
        return std::nullopt;
    }
    constexpr double kEdge = 1e-9;  // a target on a limit stays inside it
    // mechanical + 360 k for the turns k that land inside [min, max]; the one nearest `current` is the turn nearest
    // (current - mechanical) / 360, clamped into that range, or one of its neighbours.
    const double first = std::ceil((min - kEdge - mechanical) / 360.0);
    const double last = std::floor((max + kEdge - mechanical) / 360.0);
    if (first > last) {
        return std::nullopt;
    }
    const double nearest = std::clamp(std::round((current - mechanical) / 360.0), first, last);
    std::optional<double> best;
    for (const double k : {nearest - 1.0, nearest, nearest + 1.0}) {
        if (k < first || k > last) {
            continue;
        }
        const double candidate = std::clamp(mechanical + 360.0 * k, min, max);
        if (!best || std::fabs(candidate - current) < std::fabs(*best - current)) {
            best = candidate;
        }
    }
    return best;
}

}  // namespace alpacacore::util
