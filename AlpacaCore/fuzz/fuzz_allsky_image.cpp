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

// The allsky camera's published frame (HTTP or HTTPS, issue #3761): the vendored stb_image JPEG decode, the pixel cap
// checked before it, and the star count over what it decodes. A frame the decoder refuses is an AlpacaException,
// which the driver counts as a failed poll, so only crashes and sanitizer reports are findings here.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/allsky/allsky_image_analysis.h>

#include <cstddef>
#include <cstdint>
#include <string>

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data, std::size_t size) {
    namespace allsky = alpacacore::vendor::allsky;
    try {
        const allsky::GrayImage image =
            allsky::decode_allsky_jpeg(std::string(reinterpret_cast<const char*>(data), size));
        (void)allsky::analyse_allsky_image(image);
    } catch (const alpacacore::AlpacaException&) {
    }
    return 0;
}
