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
#include <string>
#include <string_view>

namespace alpacacore::vendor::playerone {

// POACameraProperties supplies a model and an optional " [custom ID]" suffix.
// SDK buffers can contain arbitrary bytes. Only store printable ASCII in the shared JSON configuration.
inline constexpr std::size_t kMaxCameraName = 256 + 16 + 3;

inline bool valid_identity_text(std::string_view text, std::size_t limit = 64) {
    return text.size() <= limit &&
           std::all_of(text.begin(), text.end(), [](unsigned char ch) { return ch >= 0x20 && ch <= 0x7e; });
}

// Empty serials use the index. A nonempty serial must identify only one listed camera.
inline bool ambiguous_camera_serial(const auto& cameras, const std::string& serial) {
    return !serial.empty() && std::count_if(cameras.begin(), cameras.end(),
                                            [&](const auto& camera) { return camera.serial_number == serial; }) > 1;
}

inline std::string camera_identity_name(const std::string& name) {
    return valid_identity_text(name, kMaxCameraName) ? name : std::string{};
}

}  // namespace alpacacore::vendor::playerone
