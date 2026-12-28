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

// The iOptron mount's replies, the same over WiFi and serial: every reply parser reads the input.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/ioptron/ioptron_protocol_wrapper.h>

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
    namespace io = alpacacore::vendor::ioptron;
    const std::string reply(reinterpret_cast<const char*>(data), size);
    read([&] {
        const auto position = io::detail::parse_position(reply);
        require(position.ra_hours >= 0.0 && position.ra_hours < 24.0 && std::isfinite(position.dec_degrees));
    });
    read([&] { (void)io::detail::parse_alt_az(reply); });
    read([&] { (void)io::detail::parse_status(reply); });
    read([&] { (void)io::detail::parse_site_location(reply); });
    read([&] { (void)io::detail::parse_park_position(reply); });
    read([&] { (void)io::detail::parse_guide_rates(reply); });
    read([&] { require(std::abs(io::detail::parse_altitude_limit(reply)) <= 89); });
    read([&] {
        io::SiteInfo site;
        io::detail::apply_gut_site_fields(site, reply);
    });
    read([&] { (void)io::iOptronProtocolWrapper::parse_utc_time(reply); });
    (void)io::model_code_to_name(reply);
    return 0;
}
