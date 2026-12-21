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

// The SkyPortal adapter's beacon datagram (UDP broadcast, any LAN host).

#include <alpacacore/vendor/celestron/celestron_aux_beacon.h>

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <string>
#include <string_view>

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data, std::size_t size) {
    const std::string_view payload{reinterpret_cast<const char*>(data), size};
    const auto beacon = alpacacore::vendor::celestron::detail::parse_aux_beacon(payload);
    if (beacon && (payload.find("Celestron") == std::string_view::npos || !beacon->ip.empty() ||
                   beacon->ssid.find('"') != std::string::npos || beacon->module.find('"') != std::string::npos)) {
        std::abort();
    }
    return 0;
}
