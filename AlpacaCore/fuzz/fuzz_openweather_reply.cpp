// AlpacaHTTP
// Copyright (c) 2025-2026 Joey Troy and contributors
//
// This file is part of AlpacaHTTP.
//
// AlpacaHTTP is licensed under the GNU Affero General Public License,
// version 3 or (at your option) any later version (AGPL-3.0-or-later),
// with an additional permission allowing combination with proprietary
// device-vendor SDKs. See the LICENSE file in this repository for the full
// license text and the vendor-SDK linking exception, or the license online at:
// https://www.gnu.org/licenses/agpl-3.0.html

// The OpenWeather current-weather reply (HTTPS). NaN is the parser's "not reported", which the driver checks before it
// serves a value, so only crashes and sanitizer reports are findings here.

#include <alpacacore/vendor/openweather/openweather_observingconditions_driver.h>

#include <cstddef>
#include <cstdint>
#include <string_view>

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data, std::size_t size) {
    (void)alpacacore::vendor::openweather::parse_openweather_current(
        std::string_view{reinterpret_cast<const char*>(data), size});
    return 0;
}
