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
#include <cstring>
#include <string>

namespace alpacacore::util {

/// The text a C SDK wrote into a fixed-size char array: up to the first NUL, or the whole array when it has none.
/// The vendor headers do not promise a terminator, and a C-string copy of a full array reads past its end (#2878).
template <std::size_t N>
std::string sdk_text(const char (&field)[N]) {
    return std::string(field, strnlen(field, N));
}

/// The int a C SDK wrote into an enum field. The C library writes an int, and a value the C++ enum does not name
/// is undefined behaviour to load as that enum; this reads it without forming one (#2878).
template <class Enum>
int sdk_raw(const Enum& field) {
    static_assert(sizeof(Enum) == sizeof(int), "an SDK enum field is an int");
    int raw = 0;
    std::memcpy(&raw, &field, sizeof(int));
    return raw;
}

}  // namespace alpacacore::util
