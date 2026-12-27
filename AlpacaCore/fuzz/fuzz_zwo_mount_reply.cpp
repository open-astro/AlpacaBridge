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

// The ZWO mount's replies, the same over WiFi and serial: every reply parser reads the input.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/sexagesimal.h>
#include <alpacacore/vendor/zwo/zwo_mount_protocol_wrapper.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <string>

namespace {

// A refused reply is an AlpacaException; any other exception ends the run as a finding.
template <class Read>
void read(const Read& call) {
    try {
        call();
    } catch (const alpacacore::AlpacaException&) {  // NOLINT(bugprone-empty-catch): the documented refusal
    }
}

void require(bool ok) {
    if (!ok) std::abort();
}

}  // namespace

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data, std::size_t size) {
    namespace zwo = alpacacore::vendor::zwo;
    const std::string reply(reinterpret_cast<const char*>(data), size);
    read([&] { (void)zwo::detail::parse_status(reply); });
    read([&] { require(std::isfinite(zwo::detail::parse_guide_rate(reply))); });
    read([&] { (void)zwo::detail::parse_site_info(reply); });
    read([&] { (void)zwo::detail::parse_time_info(reply); });
    if (const auto hours = alpacacore::util::parse_hms(reply)) require(std::isfinite(*hours));
    if (const auto angle = alpacacore::util::parse_angle_triplet(reply, false)) require(std::isfinite(*angle));
    return 0;
}
