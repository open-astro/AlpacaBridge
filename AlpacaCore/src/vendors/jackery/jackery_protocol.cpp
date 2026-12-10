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

// The Jackery codec (jackery_protocol.h) and the wrapper-local flat JSON reader (the remote_alpaca_client.cpp
// precedent, decision 0013 rule 4: no JSON library in AlpacaCore). Pure functions: no I/O, clock or lock.

#include <alpacacore/vendor/jackery/jackery_config.h>
#include <alpacacore/vendor/jackery/jackery_protocol.h>

#include <charconv>
#include <cstring>
#include <utility>

#include "jackery_serial.h"

namespace alpacacore::vendor::jackery {

namespace {

// The app's salts (v2.5.0): the advert key's and the session key's. Here only; never in a log or an error text.
constexpr std::string_view kAdvertSalt = "LYx*G!6u9#";
constexpr std::string_view kSessionSalt = "6*SY1c5B9@";

std::uint16_t be16(const std::uint8_t* p) noexcept {
    return static_cast<std::uint16_t>((static_cast<std::uint16_t>(p[0]) << 8) | p[1]);
}

std::uint16_t le16(const std::uint8_t* p) noexcept {
    return static_cast<std::uint16_t>(p[0] | (static_cast<std::uint16_t>(p[1]) << 8));
}

bool serial_chars_valid(std::string_view serial) noexcept {
    return serial.size() == kSerialLength && jackery_serial_valid(serial);
}

// ---- flat JSON reader -------------------------------------------------------------------------------------------

class FlatJsonReader {
public:
    explicit FlatJsonReader(std::string_view text) : text_(text) {}

    std::optional<JackeryProperties> read() {
        JackeryProperties out;
        skip_ws();
        if (!parse_object(1, &out)) return std::nullopt;
        skip_ws();
        if (pos_ != text_.size()) return std::nullopt;
        return out;
    }

private:
    bool at_end() const noexcept { return pos_ >= text_.size(); }
    char peek() const noexcept { return text_[pos_]; }

    void skip_ws() noexcept {
        while (!at_end()) {
            const char c = peek();
            if (c != ' ' && c != '\t' && c != '\n' && c != '\r') return;
            ++pos_;
        }
    }

    bool consume(char c) noexcept {
        if (at_end() || peek() != c) return false;
        ++pos_;
        return true;
    }

    // `top` receives the integer members when this is the top-level object; nested objects pass nullptr.
    bool parse_object(int depth, JackeryProperties* top) {
        if (depth > kMaxJsonDepth || !consume('{')) return false;
        skip_ws();
        if (consume('}')) return true;
        while (true) {
            skip_ws();
            std::string key;
            if (!parse_string(&key)) return false;
            skip_ws();
            if (!consume(':')) return false;
            skip_ws();
            std::optional<std::int64_t> integer;
            if (!parse_value(depth, &integer)) return false;
            if (top && integer) (*top)[key] = *integer;
            skip_ws();
            if (consume('}')) return true;
            if (!consume(',')) return false;
        }
    }

    bool parse_array(int depth) {
        if (depth > kMaxJsonDepth || !consume('[')) return false;
        skip_ws();
        if (consume(']')) return true;
        while (true) {
            skip_ws();
            std::optional<std::int64_t> ignored;
            if (!parse_value(depth, &ignored)) return false;
            skip_ws();
            if (consume(']')) return true;
            if (!consume(',')) return false;
        }
    }

    // A value inside a container at `depth`. Sets *integer for an integer that fits int64.
    bool parse_value(int depth, std::optional<std::int64_t>* integer) {
        if (at_end()) return false;
        switch (peek()) {
            case '{':
                return parse_object(depth + 1, nullptr);
            case '[':
                return parse_array(depth + 1);
            case '"':
                return parse_string(nullptr);
            case 't':
                return parse_literal("true");
            case 'f':
                return parse_literal("false");
            case 'n':
                return parse_literal("null");
            default:
                return parse_number(integer);
        }
    }

    bool parse_literal(std::string_view word) noexcept {
        if (text_.substr(pos_, word.size()) != word) return false;
        pos_ += word.size();
        return true;
    }

    static int hex_digit(char c) noexcept {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        return -1;
    }

    static void append_utf8(std::string* out, unsigned cp) {
        if (cp < 0x80) {
            out->push_back(static_cast<char>(cp));
        } else if (cp < 0x800) {
            out->push_back(static_cast<char>(0xC0 | (cp >> 6)));
            out->push_back(static_cast<char>(0x80 | (cp & 0x3F)));
        } else {
            out->push_back(static_cast<char>(0xE0 | (cp >> 12)));
            out->push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
            out->push_back(static_cast<char>(0x80 | (cp & 0x3F)));
        }
    }

    bool parse_escape(std::string* out) {
        if (at_end()) return false;
        const char e = text_[pos_++];
        char plain = 0;
        switch (e) {
            case '"':
            case '\\':
            case '/':
                plain = e;
                break;
            case 'b':
                plain = '\b';
                break;
            case 'f':
                plain = '\f';
                break;
            case 'n':
                plain = '\n';
                break;
            case 'r':
                plain = '\r';
                break;
            case 't':
                plain = '\t';
                break;
            case 'u': {
                if (text_.size() - pos_ < 4) return false;
                unsigned cp = 0;
                for (int i = 0; i < 4; ++i) {
                    const int d = hex_digit(text_[pos_++]);
                    if (d < 0) return false;
                    cp = (cp << 4) | static_cast<unsigned>(d);
                }
                if (out) append_utf8(out, cp);
                return true;
            }
            default:
                return false;
        }
        if (out) out->push_back(plain);
        return true;
    }

    // A string; its decoded text goes to *out when out is set.
    bool parse_string(std::string* out) {
        if (!consume('"')) return false;
        while (!at_end()) {
            const char c = text_[pos_++];
            if (c == '"') return true;
            if (static_cast<unsigned char>(c) < 0x20) return false;
            if (c == '\\') {
                if (!parse_escape(out)) return false;
            } else if (out) {
                out->push_back(c);
            }
        }
        return false;
    }

    bool parse_digits() noexcept {
        const std::size_t start = pos_;
        while (!at_end() && peek() >= '0' && peek() <= '9') ++pos_;
        return pos_ > start;
    }

    // JSON number grammar; *integer is set when it has no fraction or exponent and fits int64.
    bool parse_number(std::optional<std::int64_t>* integer) {
        const std::size_t start = pos_;
        consume('-');
        if (at_end()) return false;
        if (peek() == '0') {
            ++pos_;
        } else if (!parse_digits()) {
            return false;
        }
        bool whole = true;
        if (consume('.')) {
            whole = false;
            if (!parse_digits()) return false;
        }
        if (!at_end() && (peek() == 'e' || peek() == 'E')) {
            whole = false;
            ++pos_;
            if (!consume('+')) consume('-');
            if (!parse_digits()) return false;
        }
        if (whole) {
            std::int64_t value = 0;
            const char* first = text_.data() + start;
            const char* last = text_.data() + pos_;
            const auto result = std::from_chars(first, last, value);
            if (result.ec == std::errc{} && result.ptr == last) *integer = value;
        }
        return true;
    }

    std::string_view text_;
    std::size_t pos_ = 0;
};

}  // namespace

// ---- checksums and cipher ---------------------------------------------------------------------------------------

std::uint16_t crc16_modbus(std::span<const std::uint8_t> data) noexcept {
    std::uint16_t crc = 0xFFFF;
    for (const std::uint8_t byte : data) {
        crc ^= byte;
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 1U) ? static_cast<std::uint16_t>((crc >> 1) ^ 0xA001U) : static_cast<std::uint16_t>(crc >> 1);
        }
    }
    return crc;
}

void rc4_apply(std::span<const std::uint8_t> key, std::span<std::uint8_t> data) noexcept {
    if (key.empty()) return;
    std::array<std::uint8_t, 256> s{};
    for (std::size_t i = 0; i < s.size(); ++i) s[i] = static_cast<std::uint8_t>(i);
    std::uint8_t j = 0;
    for (std::size_t i = 0; i < s.size(); ++i) {
        j = static_cast<std::uint8_t>(j + s[i] + key[i % key.size()]);
        std::swap(s[i], s[j]);
    }
    std::uint8_t i = 0;
    j = 0;
    for (std::uint8_t& byte : data) {
        i = static_cast<std::uint8_t>(i + 1);
        j = static_cast<std::uint8_t>(j + s[i]);
        std::swap(s[i], s[j]);
        byte ^= s[static_cast<std::uint8_t>(s[i] + s[j])];
    }
}

// ---- advert -----------------------------------------------------------------------------------------------------

std::optional<std::string> serial_from_advert(std::uint16_t company_id, std::span<const std::uint8_t> manufacturer) {
    if (manufacturer.size() != kSerialLength - 1) return std::nullopt;
    std::string serial;
    serial.reserve(kSerialLength);
    serial.push_back(static_cast<char>(company_id >> 8));
    for (const std::uint8_t b : manufacturer) serial.push_back(static_cast<char>(b));
    if (!serial_chars_valid(serial)) return std::nullopt;
    return serial;
}

std::optional<AdvertInfo> decode_service_data(std::string_view serial, std::uint16_t company_id,
                                              std::span<const std::uint8_t> service_data) {
    if (!serial_chars_valid(serial) || service_data.size() != kServiceDataLength) return std::nullopt;
    std::vector<std::uint8_t> key;
    key.reserve(3 + 5 + kAdvertSalt.size());
    key.insert(key.end(), serial.begin(), serial.begin() + 3);
    key.insert(key.end(), serial.begin() + 10, serial.end());
    key.insert(key.end(), kAdvertSalt.begin(), kAdvertSalt.end());

    std::array<std::uint8_t, kServiceDataLength> p{};
    std::memcpy(p.data(), service_data.data(), p.size());
    rc4_apply(key, p);
    if (crc16_modbus(std::span<const std::uint8_t>(p.data(), 12)) != le16(p.data() + 12)) return std::nullopt;
    const std::uint8_t salt = p[11];
    for (std::size_t i = 0; i < 11; ++i) p[i] ^= salt;

    AdvertInfo info;
    info.app_type = static_cast<std::uint8_t>(company_id & 0xFF);
    info.model_code = be16(p.data());
    std::memcpy(info.guid.data(), p.data() + 2, kGuidLength);
    info.battery_percent = p[8];
    info.reset_mark = be16(p.data() + 9);
    return info;
}

// ---- session key and the one encoder ----------------------------------------------------------------------------

SessionKey SessionKey::derive(std::string_view serial, const std::array<std::uint8_t, kGuidLength>& guid) {
    SessionKey key;
    for (std::size_t i = 0; i < 6; ++i) {
        const std::size_t at = 9 + i;
        key.bytes_[i] = at < serial.size() ? static_cast<std::uint8_t>(serial[at]) : 0;
    }
    std::memcpy(key.bytes_.data() + 6, guid.data(), kGuidLength);
    std::memcpy(key.bytes_.data() + 6 + kGuidLength, kSessionSalt.data(), kSessionSalt.size());
    return key;
}

SessionKey::~SessionKey() {
    volatile std::uint8_t* p = bytes_.data();
    for (std::size_t i = 0; i < bytes_.size(); ++i) p[i] = 0;
}

std::array<std::uint8_t, kStatusQueryLength> encrypt_status_query(const SessionKey& key, std::uint8_t salt) {
    const std::uint8_t s = salt == 0 ? 1 : salt;
    std::array<std::uint8_t, kStatusQueryLength> out{};
    for (std::size_t i = 0; i < kStatusQueryPlain.size(); ++i) out[i] = kStatusQueryPlain[i] ^ s;
    out[6] = s;
    const std::uint16_t crc = crc16_modbus(std::span<const std::uint8_t>(out.data(), 7));
    out[7] = static_cast<std::uint8_t>(crc & 0xFF);
    out[8] = static_cast<std::uint8_t>(crc >> 8);
    rc4_apply(key.bytes(), out);
    return out;
}

// ---- notifications ----------------------------------------------------------------------------------------------

std::optional<ReplyFrame> decode_notification(const SessionKey& key, std::span<const std::uint8_t> wire) {
    if (wire.size() > kMaxNotificationBytes || wire.size() < 8) return std::nullopt;
    std::vector<std::uint8_t> p(wire.begin(), wire.end());
    rc4_apply(key.bytes(), p);
    const std::size_t n = p.size();
    if (crc16_modbus(std::span<const std::uint8_t>(p.data(), n - 2)) != le16(p.data() + n - 2)) return std::nullopt;
    const std::uint8_t salt = p[n - 3];
    const std::size_t m = n - 3;  // DF EC + header + body
    for (std::size_t i = 0; i < m; ++i) p[i] ^= salt;
    if (m < 6 || p[0] != 0xDF || p[1] != 0xEC) return std::nullopt;

    const std::uint8_t* h = p.data() + 2;
    ReplyFrame frame;
    frame.paged = (h[0] & 0x80) != 0;
    frame.code = static_cast<std::uint8_t>(h[0] & 0x7F);
    frame.action_id = h[1];
    frame.msg_type = h[2];
    const std::size_t length = h[3];
    std::size_t offset = 6;
    if (frame.paged) {
        if (m < 10) return std::nullopt;
        frame.page = be16(h + 4);
        frame.page_count = be16(h + 6);
        if (frame.page < 1 || frame.page_count < 1 || frame.page > frame.page_count ||
            frame.page_count > kMaxReplyPages) {
            return std::nullopt;
        }
        offset = 10;
    }
    if (m - offset != length) return std::nullopt;
    frame.body.assign(p.begin() + static_cast<std::ptrdiff_t>(offset), p.begin() + static_cast<std::ptrdiff_t>(m));
    return frame;
}

PageAssembler::Result PageAssembler::add(const ReplyFrame& frame) {
    complete_.reset();
    if (!frame.paged) {
        clear();
        complete_ = std::string(frame.body.begin(), frame.body.end());
        return Result::Complete;
    }
    if (frame.page < 1 || frame.page_count < 1 || frame.page > frame.page_count || frame.page_count > kMaxReplyPages) {
        clear();
        return Result::Rejected;
    }
    if (page_count_ != 0 && frame.page_count != page_count_) {
        clear();
        return Result::Rejected;
    }
    page_count_ = frame.page_count;
    if (pages_.count(frame.page) != 0) return Result::Incomplete;  // a duplicate: the first copy stays
    if (total_ + frame.body.size() > kMaxReplyBytes) {
        clear();
        return Result::Rejected;
    }
    total_ += frame.body.size();
    pages_.emplace(frame.page, frame.body);
    if (pages_.size() < page_count_) return Result::Incomplete;

    std::string text;
    text.reserve(total_);
    for (const auto& [page, body] : pages_) text.append(body.begin(), body.end());
    clear();
    complete_ = std::move(text);
    return Result::Complete;
}

std::string PageAssembler::take() {
    std::string out = complete_ ? std::move(*complete_) : std::string();
    complete_.reset();
    return out;
}

void PageAssembler::clear() noexcept {
    pages_.clear();
    page_count_ = 0;
    total_ = 0;
    complete_.reset();
}

// ---- properties -------------------------------------------------------------------------------------------------

std::optional<JackeryProperties> parse_properties(std::string_view json) {
    if (json.size() > kMaxReplyBytes) return std::nullopt;
    return FlatJsonReader(json).read();
}

void merge_push(JackeryProperties& into, const JackeryProperties& push) {
    for (const auto& [key, value] : push) into[key] = value;
}

JackeryStatus status_from(const JackeryProperties& properties) {
    const auto get = [&](std::string_view key) -> std::optional<std::int64_t> {
        const auto it = properties.find(key);
        if (it == properties.end()) return std::nullopt;
        return it->second;
    };
    JackeryStatus status;
    status.battery_percent = get("rb");
    status.input_watts = get("ip");
    status.output_watts = get("op");
    status.battery_temp_decic = get("bt");
    status.time_to_full_decih = get("it");
    status.time_to_empty_decih = get("ot");
    status.error_code = get("ec");
    return status;
}

bool next_is_safe(std::optional<bool> previous, std::int64_t percent, std::int64_t unsafe_below,
                  std::int64_t hysteresis) noexcept {
    if (previous && *previous) return percent >= unsafe_below;
    return percent >= unsafe_below + hysteresis;
}

// ---- configuration ----------------------------------------------------------------------------------------------

std::optional<std::string> jackery_config_refusal(const JackeryConfig& config) {
    return jackery_settings_refusal(config.serial_number, config.unsafe_below_percent, config.hysteresis_percent);
}

}  // namespace alpacacore::vendor::jackery
