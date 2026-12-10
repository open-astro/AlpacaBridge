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

// The configuration of one Jackery device (SafetyMonitor or Switch). Both devices of one power station name the same
// serial and meet at Connect in the JackeryLink registry. The Switch ignores the two thresholds.

#include <cstdint>
#include <optional>
#include <string>

namespace alpacacore::vendor::jackery {

struct JackeryConfig {
    std::string serial_number;               // the 15 letters and digits on the label; any case
    std::int64_t unsafe_below_percent = 20;  // SafetyMonitor: unsafe below this charge
    std::int64_t hysteresis_percent = 5;     // SafetyMonitor: safe again at unsafe_below + hysteresis
};

/// The text a factory throws as InvalidValue for `config`, the same text the catalog's normalize gives (serial, then
/// unsafeBelowPercent 1..99, then hysteresisPercent 0..20, then their sum <= 100). nullopt when it can be built.
std::optional<std::string> jackery_config_refusal(const JackeryConfig& config);

}  // namespace alpacacore::vendor::jackery
