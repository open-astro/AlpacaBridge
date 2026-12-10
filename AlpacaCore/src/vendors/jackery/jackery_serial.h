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

// The Jackery configuration refusals, dependency-free so every user shares one text: the catalog's normalize
// (jackery_fields.h, compiled in every build including vendors-OFF), jackery_config_refusal() (the factories) and
// the codec's advert serial check. No vendor or catalog header here.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

namespace alpacacore::vendor::jackery {

/// Characters in a Jackery serial number, as the unit broadcasts it and prints it on its label.
inline constexpr std::size_t kConfigSerialLength = 15;

inline constexpr std::int64_t kUnsafeBelowMin = 1;
inline constexpr std::int64_t kUnsafeBelowMax = 99;
inline constexpr std::int64_t kHysteresisMin = 0;
inline constexpr std::int64_t kHysteresisMax = 20;

inline constexpr const char* kSerialRefusal =
    "serialNumber must be the 15 letters and digits on the unit's label or in the Jackery app";
inline constexpr const char* kUnsafeBelowRefusal = "unsafeBelowPercent must be between 1 and 99";
inline constexpr const char* kHysteresisRefusal = "hysteresisPercent must be between 0 and 20";
inline constexpr const char* kThresholdSumRefusal = "unsafeBelowPercent + hysteresisPercent must not exceed 100";

/// Exactly 15 ASCII letters or digits. Also the byte bound on the field: the catalog gives a DeviceId none.
inline bool jackery_serial_valid(std::string_view serial) noexcept {
    if (serial.size() != kConfigSerialLength) return false;
    for (const char c : serial) {
        const bool digit = c >= '0' && c <= '9';
        const bool upper = c >= 'A' && c <= 'Z';
        const bool lower = c >= 'a' && c <= 'z';
        if (!digit && !upper && !lower) return false;
    }
    return true;
}

/// The serial as the registry keys it: ASCII upper case (the unit broadcasts it upper case).
inline std::string jackery_serial_upper(std::string_view serial) {
    std::string out(serial);
    for (char& c : out) {
        if (c >= 'a' && c <= 'z') c = static_cast<char>(c - 'a' + 'A');
    }
    return out;
}

/// The one refusal both the catalog and the factories use, in this order: serial, then each threshold's range,
/// then their sum. nullopt when the configuration can be built.
inline std::optional<std::string> jackery_settings_refusal(std::string_view serial, std::int64_t unsafe_below_percent,
                                                           std::int64_t hysteresis_percent) {
    if (!jackery_serial_valid(serial)) return std::string(kSerialRefusal);
    if (unsafe_below_percent < kUnsafeBelowMin || unsafe_below_percent > kUnsafeBelowMax) {
        return std::string(kUnsafeBelowRefusal);
    }
    if (hysteresis_percent < kHysteresisMin || hysteresis_percent > kHysteresisMax) {
        return std::string(kHysteresisRefusal);
    }
    if (unsafe_below_percent + hysteresis_percent > 100) return std::string(kThresholdSumRefusal);
    return std::nullopt;
}

}  // namespace alpacacore::vendor::jackery
