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

// How long a camera serves a cached thermal reading (CCDTemperature, CoolerPower) that it cannot renew (issue #3924).
// The QHY and ToupTek-family cameras make no thermal SDK call while an exposure runs, because such a call can cost the
// frame. The last reading then only gets older, and an old one hides a cooler that failed.

#include <alpacacore/util/error_handling.h>

#include <chrono>
#include <optional>
#include <string>

namespace alpacacore::util {

inline constexpr std::chrono::seconds kThermalReadingLimit{10};

// Throws InvalidOperation for `member` when its last good reading is older than kThermalReadingLimit, or when there is
// none (`age` is empty). `age` is counted on the driver's task clock. DeviceState then omits the member. The answer is
// the asked-too-early one, so the router logs it at DEBUG: a client polls the temperature through a long exposure.
inline void require_current_thermal_reading(std::optional<std::chrono::nanoseconds> age, const std::string& member) {
    if (age && *age <= kThermalReadingLimit) return;
    throw AlpacaException::asked_too_early(member + " has no reading from the last " +
                                           std::to_string(kThermalReadingLimit.count()) +
                                           " s; the camera is not read while it is busy, such as during an exposure");
}

}  // namespace alpacacore::util
