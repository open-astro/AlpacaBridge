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

#include <alpacahttp/request.h>

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <string>
#include <string_view>

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data, std::size_t size) {
    alpacahttp::Request request;
    if (!request.parse(std::string_view{reinterpret_cast<const char*>(data), size})) {
        return 0;
    }

    if (request.body().size() > alpacahttp::Request::kMaxBodyBytes) {
        std::abort();
    }
    if (request.has_header("content-length")) {
        const auto length = request.get_header("content-length");
        std::size_t consumed = 0;
        if (std::stoul(length, &consumed) != request.body().size() || consumed != length.size()) {
            std::abort();
        }
    }
    return 0;
}
