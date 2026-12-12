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

// Celestron AUX frames (CGX mounts over USB or WiFi, the dew heater) and NexStar handset replies (Celestron and
// SynScan). The AUX decoder sees the raw input and a copy with its checksum corrected, so the frame fields are reached.

#include <alpacacore/util/nexstar_frame.h>
#include <alpacacore/vendor/celestron/celestron_cgx_protocol.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

namespace cel = alpacacore::vendor::celestron;

void require(bool ok) {
    if (!ok) std::abort();
}

// A decoded frame encodes back to the same bytes. std::invalid_argument is the documented refusal; any other
// exception escapes and ends the run as a finding.
void decode(std::span<const std::uint8_t> bytes) {
    try {
        const auto frame = cel::decode_aux_frame(bytes);
        const auto encoded = cel::encode_aux_frame(frame);
        require(std::equal(encoded.begin(), encoded.end(), bytes.begin(), bytes.end()));
    } catch (const std::invalid_argument&) {  // NOLINT(bugprone-empty-catch): the documented refusal
    }
}

void axis_pair(const std::string& reply, bool precise) {
    const auto pair = alpacacore::util::parse_axis_pair_response(reply, precise);
    const std::uint32_t limit = precise ? 1U << 24 : 1U << 16;
    if (pair) require(pair->first < limit && pair->second < limit);
}

}  // namespace

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data, std::size_t size) {
    const std::span<const std::uint8_t> input{data, size};
    decode(input);
    if (size >= 2) {
        // The checksum is the two's complement of the byte sum from the length byte to the last payload byte.
        std::vector<std::uint8_t> fixed(input.begin(), input.end());
        unsigned int sum = 0;
        for (std::size_t i = 1; i + 1 < fixed.size(); ++i) sum += fixed[i];
        fixed.back() = static_cast<std::uint8_t>(0U - sum);
        decode(fixed);
    }

    const std::string reply(reinterpret_cast<const char*>(data), size);
    axis_pair(reply, false);
    axis_pair(reply, true);
    const int mode = alpacacore::util::parse_mode_byte(reply);
    require(mode >= 0 && mode <= 255);
    return 0;
}
