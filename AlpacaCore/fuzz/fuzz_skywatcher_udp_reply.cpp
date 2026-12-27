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

// The Sky-Watcher motor controller's UDP replies (WiFi): the discovery answer, the reply match and the payloads.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/skywatcher/skywatcher_protocol_wrapper.h>

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <string>
#include <string_view>

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data, std::size_t size) {
    namespace sw = alpacacore::vendor::skywatcher;
    const std::string_view datagram{reinterpret_cast<const char*>(data), size};
    (void)sw::detail::version_from_datagram(datagram);

    const std::string reply = sw::detail::datagram_text(datagram);
    try {
        if (sw::detail::is_ok_reply(reply, 6)) {
            const std::uint32_t value = sw::SkyWatcherProtocolWrapper::decode_u24(reply.substr(1));
            if (value > 0xFFFFFF ||
                sw::SkyWatcherProtocolWrapper::decode_u24(sw::SkyWatcherProtocolWrapper::encode_u24(value)) != value) {
                std::abort();
            }
        }
        if (sw::detail::is_ok_reply(reply, 3)) (void)sw::detail::parse_axis_status(reply.substr(1));
        if (sw::detail::is_ok_reply(reply, -1)) (void)sw::SkyWatcherProtocolWrapper::decode_u24(reply.substr(1));
    } catch (const alpacacore::AlpacaException&) {  // NOLINT(bugprone-empty-catch): the documented refusal
    }
    return 0;
}
