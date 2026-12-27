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

// Which serial numbers and model names a ToupTek-family camera entry may carry (issue #4124). No SDK or vendor
// wrapper header: the catalog schemas include this file and compile in every build.

#include <algorithm>
#include <cstddef>
#include <string>

namespace alpacacore::vendor::touptek {

// Toupcam_get_SerialNumber writes at most 32 characters.
inline constexpr std::size_t kToupSerialMaxLength = 32;
inline constexpr std::size_t kToupNameMaxLength = 64;

/// Whether @p serial can name one camera: printable ASCII without spaces, at most 32 characters, and not one
/// character repeated (an unprogrammed "0000..." names every such camera, so it names none).
inline bool toup_serial_names_a_camera(const std::string& serial) {
    return !serial.empty() && serial.size() <= kToupSerialMaxLength &&
           std::all_of(serial.begin(), serial.end(), [](char c) { return c > 0x20 && c < 0x7f; }) &&
           std::any_of(serial.begin(), serial.end(), [&serial](char c) { return c != serial.front(); });
}

/// Whether @p name is a model name an entry may store: printable ASCII, at most 64 characters. Empty is none.
inline bool toup_camera_name_valid(const std::string& name) {
    return name.size() <= kToupNameMaxLength &&
           std::all_of(name.begin(), name.end(), [](char c) { return c >= 0x20 && c < 0x7f; });
}

}  // namespace alpacacore::vendor::touptek
