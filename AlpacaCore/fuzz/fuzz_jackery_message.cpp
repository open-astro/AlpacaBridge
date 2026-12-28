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

// The Jackery Explorer's Bluetooth LE adverts and EE02 notifications (any device in radio range). Raw input reaches
// each decoder's rejection path; the frames built from it carry a valid CRC under a made-up session key, so
// decode_notification reaches its header, paging and body checks and PageAssembler sees accepted pages.

#include <alpacacore/vendor/jackery/jackery_protocol.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <span>
#include <string_view>
#include <vector>

namespace {

namespace jk = alpacacore::vendor::jackery;

constexpr std::string_view kSerial = "AB1234567890XYZ";  // made up: no real unit
constexpr std::array<std::uint8_t, jk::kGuidLength> kGuid{0x01, 0x23, 0x45, 0x67, 0x89, 0xAB};

void require(bool ok) {
    if (!ok) std::abort();
}

// DF EC + content, salted, then the salt and CRC-16/MODBUS low byte first, all RC4'd: the unit's frame layout.
std::vector<std::uint8_t> encode(const jk::SessionKey& key, std::span<const std::uint8_t> content, std::uint8_t salt) {
    std::vector<std::uint8_t> p{0xDF, 0xEC};
    p.insert(p.end(), content.begin(), content.end());
    for (auto& b : p) b ^= salt;
    p.push_back(salt);
    const std::uint16_t crc = jk::crc16_modbus(p);
    p.push_back(static_cast<std::uint8_t>(crc & 0xFF));
    p.push_back(static_cast<std::uint8_t>(crc >> 8));
    jk::rc4_apply(key.bytes(), p);
    return p;
}

void check_complete(jk::PageAssembler& assembler) {
    const auto message = assembler.take();
    require(message.size() <= jk::kMaxReplyBytes);
    (void)jk::parse_properties(message);
}

}  // namespace

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data, std::size_t size) {
    const std::span<const std::uint8_t> input{data, size};
    static const auto key = jk::SessionKey::derive(kSerial, kGuid);

    if (size >= 2) {
        const auto company_id = static_cast<std::uint16_t>((data[0] << 8) | data[1]);
        if (const auto serial = jk::serial_from_advert(company_id, input.subspan(2))) {
            require(serial->size() == jk::kSerialLength);
        }
        (void)jk::decode_service_data(kSerial, company_id, input.subspan(2));
    }
    (void)jk::decode_notification(key, input);
    (void)jk::parse_properties(std::string_view{reinterpret_cast<const char*>(data), size});

    // The rest is a run of frames, each a length byte, a salt byte and that many bytes of header + body.
    jk::PageAssembler assembler;
    for (std::size_t at = 0; at + 2 <= size;) {
        const std::size_t length = data[at];
        const std::uint8_t salt = data[at + 1];
        at += 2;
        const auto content = input.subspan(at, std::min(length, size - at));
        at += content.size();
        const auto frame = jk::decode_notification(key, encode(key, content, salt));
        if (!frame) continue;
        if (assembler.add(*frame) == jk::PageAssembler::Result::Complete) check_complete(assembler);
    }
    return 0;
}
