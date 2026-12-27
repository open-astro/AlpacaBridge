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

#include <cstddef>
#include <initializer_list>
#include <string>
#include <string_view>

namespace alpacacore::util {

/// The longest Description ASCOM allows on every device interface: it must fit one FITS header line.
inline constexpr std::size_t kMaxDescriptionLength = 64;

/// @p text followed by each of @p details that still fits in kMaxDescriptionLength, in order. A detail carries its own
/// separator (" on /dev/ttyUSB0"); an empty one adds nothing, and one that does not fit is left out whole.
inline std::string describe_device(std::string text, std::initializer_list<std::string_view> details) {
    for (const auto detail : details) {
        if (text.size() + detail.size() <= kMaxDescriptionLength) text += detail;
    }
    return text;
}

/// How a Description names a serial port: the link name of a /dev/serial/by-id/ path, any other path as it is.
inline std::string_view short_port_name(std::string_view path) {
    constexpr std::string_view kById = "/dev/serial/by-id/";
    return path.starts_with(kById) ? path.substr(kById.size()) : path;
}

}  // namespace alpacacore::util
