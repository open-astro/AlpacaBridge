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

// The Jackery Bluetooth LE codec (jackery_protocol.h, decision 0028): checksums and cipher against published
// vectors, the advert decode through a test-side encoder, the session key layout, the one status-query encoder,
// notification decode (the rig's reply and push header shapes), page reassembly, the flat JSON reader, the push
// merge, the typed status, the hysteresis verdict and the configuration refusals.
//
// Synthetic identity only: serial "TESTJACKERY0001" and a made-up GUID. No real unit's serial, GUID, address or
// captured ciphertext is committed (decision 0028 rule 11).

#include <alpacacore/vendor/jackery/jackery_config.h>
#include <alpacacore/vendor/jackery/jackery_protocol.h>

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "../src/vendors/jackery/jackery_serial.h"
#include "catch2_compat.h"

using namespace alpacacore::vendor::jackery;

namespace {

using Bytes = std::vector<std::uint8_t>;

constexpr std::string_view kSerial = "TESTJACKERY0001";
constexpr std::array<std::uint8_t, kGuidLength> kGuid{0x11, 0x22, 0x33, 0x44, 0x55, 0x66};
// The app's salts, repeated here so the layout test pins them (the codec keeps its own copies in the .cpp).
constexpr std::string_view kAdvertSaltForTest = "LYx*G!6u9#";
constexpr std::string_view kSessionSaltForTest = "6*SY1c5B9@";

Bytes bytes_of(std::string_view text) { return Bytes(text.begin(), text.end()); }

std::string text_of(const Bytes& bytes) { return std::string(bytes.begin(), bytes.end()); }

void put_le16(Bytes& out, std::uint16_t v) {
    out.push_back(static_cast<std::uint8_t>(v & 0xFF));
    out.push_back(static_cast<std::uint8_t>(v >> 8));
}

// The unit's side of the advert: model BE16, GUID, battery, reset mark BE16, XOR salt, salt, CRC LE, RC4.
Bytes encode_service_data(std::string_view serial, std::uint16_t model, const std::array<std::uint8_t, 6>& guid,
                          std::uint8_t battery, std::uint16_t reset_mark, std::uint8_t salt) {
    // One list, not insert then push_back: GCC 13 at -O3 reports a false -Wstringop-overflow on that (nightly
    // 2026-12-09). Reserved for the salt and CRC appended below.
    Bytes p{static_cast<std::uint8_t>(model >> 8),
            static_cast<std::uint8_t>(model & 0xFF),
            guid[0],
            guid[1],
            guid[2],
            guid[3],
            guid[4],
            guid[5],
            battery,
            static_cast<std::uint8_t>(reset_mark >> 8),
            static_cast<std::uint8_t>(reset_mark & 0xFF)};
    p.reserve(p.size() + 3);
    for (auto& b : p) b ^= salt;
    p.push_back(salt);
    put_le16(p, crc16_modbus(p));
    std::string key(serial.substr(0, 3));
    key += serial.substr(10, 5);
    key += kAdvertSaltForTest;
    const Bytes k = bytes_of(key);
    rc4_apply(k, p);
    return p;
}

// The unit's side of a notification: `prefix` (DF EC on the wire) + `content` (header + body), XOR salt, salt, CRC LE,
// RC4 with the session key. Free to build malformed frames.
Bytes encode_frame(const SessionKey& key, const Bytes& content, std::uint8_t salt = 0x37,
                   std::array<std::uint8_t, 2> prefix = {0xDF, 0xEC}) {
    Bytes p{prefix[0], prefix[1]};
    p.insert(p.end(), content.begin(), content.end());
    for (auto& b : p) b ^= salt;
    p.push_back(salt);
    put_le16(p, crc16_modbus(p));
    rc4_apply(key.bytes(), p);
    return p;
}

Bytes header(std::uint8_t b0, std::uint8_t action, std::uint8_t msg_type, std::uint8_t length) {
    return Bytes{b0, action, msg_type, length};
}

Bytes paged_header(std::uint8_t b0, std::uint8_t action, std::uint8_t msg_type, std::uint8_t length, std::uint16_t page,
                   std::uint16_t count) {
    return Bytes{b0,
                 action,
                 msg_type,
                 length,
                 static_cast<std::uint8_t>(page >> 8),
                 static_cast<std::uint8_t>(page & 0xFF),
                 static_cast<std::uint8_t>(count >> 8),
                 static_cast<std::uint8_t>(count & 0xFF)};
}

Bytes concat(Bytes a, const Bytes& b) {
    a.insert(a.end(), b.begin(), b.end());
    return a;
}

ReplyFrame page_frame(std::uint16_t page, std::uint16_t count, std::string_view body) {
    ReplyFrame f;
    f.msg_type = kMsgTypeReply;
    f.paged = true;
    f.page = page;
    f.page_count = count;
    f.body = bytes_of(body);
    return f;
}

ReplyFrame unpaged_frame(std::string_view body) {
    ReplyFrame f;
    f.msg_type = kMsgTypePush;
    f.body = bytes_of(body);
    return f;
}

SessionKey test_key() { return SessionKey::derive(kSerial, kGuid); }

}  // namespace

TEST_CASE("Jackery protocol - CRC-16/MODBUS and RC4 match their published vectors", "[jackery][protocol][unit]") {
    // CRC-16/MODBUS check value (reveng catalogue): "123456789" -> 0x4B37, carried on the wire as 37 4B.
    CHECK(crc16_modbus(bytes_of("123456789")) == 0x4B37);
    CHECK(crc16_modbus({}) == 0xFFFF);

    // RFC 6229, 40-bit key 0x0102030405, keystream offset 0.
    const Bytes key{0x01, 0x02, 0x03, 0x04, 0x05};
    Bytes zeros(16, 0);
    rc4_apply(key, zeros);
    CHECK(zeros ==
          Bytes{0xb2, 0x39, 0x63, 0x05, 0xf0, 0x3d, 0xc0, 0x27, 0xcc, 0xc3, 0x52, 0x4a, 0x0a, 0x11, 0x18, 0xa8});

    // The classic "Key"/"Plaintext" vector, and RC4 is its own inverse with a fresh schedule each call.
    Bytes text = bytes_of("Plaintext");
    rc4_apply(bytes_of("Key"), text);
    CHECK(text == Bytes{0xbb, 0xf3, 0x16, 0xe8, 0xd9, 0x40, 0xaf, 0x0a, 0xd3});
    rc4_apply(bytes_of("Key"), text);
    CHECK(text_of(text) == "Plaintext");

    // An empty key leaves the data alone.
    Bytes untouched{1, 2, 3};
    rc4_apply({}, untouched);
    CHECK(untouched == Bytes{1, 2, 3});
}

TEST_CASE("Jackery protocol - the serial comes from the advert's manufacturer data", "[jackery][protocol][unit]") {
    const std::uint16_t company = static_cast<std::uint16_t>(('T' << 8) | 0x01);
    const Bytes tail = bytes_of(kSerial.substr(1));
    REQUIRE(tail.size() == 14);
    CHECK(serial_from_advert(company, tail) == std::optional<std::string>(std::string(kSerial)));

    // Case is kept: the codec reports what the unit broadcast.
    const Bytes lower = bytes_of("estjackery0001");
    CHECK(serial_from_advert(static_cast<std::uint16_t>(('t' << 8) | 0x01), lower) ==
          std::optional<std::string>("testjackery0001"));

    SECTION("refusals") {
        CHECK_FALSE(serial_from_advert(company, Bytes(tail.begin(), tail.end() - 1)));  // 13 bytes
        Bytes fifteen = tail;
        fifteen.push_back('9');
        CHECK_FALSE(serial_from_advert(company, fifteen));
        Bytes dash = tail;
        dash[5] = '-';
        CHECK_FALSE(serial_from_advert(company, dash));
        CHECK_FALSE(serial_from_advert(0x0001, tail));  // serial[0] would be NUL
        CHECK_FALSE(serial_from_advert(company, {}));
    }
}

TEST_CASE("Jackery protocol - the 0xBDEE service data decodes from a test-side encoder", "[jackery][protocol][unit]") {
    const std::uint16_t company = static_cast<std::uint16_t>(('T' << 8) | 0x21);
    const Bytes wire = encode_service_data(kSerial, 8, kGuid, 75, 0x0102, 0x5A);
    REQUIRE(wire.size() == kServiceDataLength);

    const auto info = decode_service_data(kSerial, company, wire);
    REQUIRE(info);
    CHECK(info->app_type == 0x21);
    CHECK(info->model_code == kSupportedModelCode);
    CHECK(info->guid == kGuid);
    CHECK(info->battery_percent == 75);
    CHECK(info->reset_mark == 0x0102);

    // A different salt gives other bytes and the same fields.
    const Bytes other = encode_service_data(kSerial, 9, kGuid, 3, 0xBEEF, 0x00);
    CHECK(other != wire);
    const auto info9 = decode_service_data(kSerial, company, other);
    REQUIRE(info9);
    CHECK(info9->model_code == 9);
    CHECK(info9->battery_percent == 3);
    CHECK(info9->reset_mark == 0xBEEF);

    SECTION("refusals") {
        Bytes bad_crc = wire;
        bad_crc[3] ^= 0x01;
        CHECK_FALSE(decode_service_data(kSerial, company, bad_crc));
        CHECK_FALSE(decode_service_data(kSerial, company, Bytes(wire.begin(), wire.end() - 1)));  // 13 bytes
        Bytes fifteen = wire;
        fifteen.push_back(0);
        CHECK_FALSE(decode_service_data(kSerial, company, fifteen));
        CHECK_FALSE(decode_service_data("TESTJACKERY000", company, wire));   // 14 characters
        CHECK_FALSE(decode_service_data("TESTJACKERY000!", company, wire));  // not a letter or digit
        // Another unit's serial derives another advert key, so the CRC no longer holds.
        CHECK_FALSE(decode_service_data("TESTJACKERY0002", company, wire));
    }
}

TEST_CASE("Jackery protocol - the session key is serial characters 9 to 14 + GUID + the session salt",
          "[jackery][protocol][unit]") {
    const SessionKey key = test_key();
    const auto bytes = key.bytes();
    REQUIRE(bytes.size() == kSessionKeyLength);

    Bytes expected = bytes_of("RY0001");  // kSerial[9..15)
    expected.insert(expected.end(), kGuid.begin(), kGuid.end());
    const Bytes salt = bytes_of(kSessionSaltForTest);
    expected.insert(expected.end(), salt.begin(), salt.end());
    CHECK(Bytes(bytes.begin(), bytes.end()) == expected);

    // A copy holds the same bytes.
    const SessionKey copy = key;  // NOLINT(performance-unnecessary-copy-initialization): the copy is what this checks
    CHECK(Bytes(copy.bytes().begin(), copy.bytes().end()) == expected);

    // A short serial is padded with zeros rather than read out of bounds.
    const SessionKey short_key = SessionKey::derive("ABCDEFGHIJK", kGuid);  // 11 characters: [9..11) = "JK"
    const auto s = short_key.bytes();
    CHECK(s[0] == 'J');
    CHECK(s[1] == 'K');
    CHECK(s[2] == 0);
    CHECK(s[5] == 0);
    CHECK(s[6] == 0x11);
}

TEST_CASE("Jackery protocol - only the status query can be framed: every salt decrypts to DFEC00FC0300",
          "[jackery][protocol][unit]") {
    const SessionKey key = test_key();
    for (int salt = 0; salt <= 255; ++salt) {
        INFO("salt " << salt);
        const auto wire = encrypt_status_query(key, static_cast<std::uint8_t>(salt));
        Bytes p(wire.begin(), wire.end());
        rc4_apply(key.bytes(), p);
        const std::uint8_t s = salt == 0 ? 1 : static_cast<std::uint8_t>(salt);
        CHECK(p[6] == s);
        const std::uint16_t crc = crc16_modbus(std::span<const std::uint8_t>(p.data(), 7));
        CHECK(p[7] == (crc & 0xFF));  // CRC low byte first
        CHECK(p[8] == (crc >> 8));
        for (std::size_t i = 0; i < kStatusQueryPlain.size(); ++i) {
            CHECK(static_cast<std::uint8_t>(p[i] ^ s) == kStatusQueryPlain[i]);
        }
        // The read side agrees: an unpaged, code-0, action-FC, message-type-3 frame with no body.
        const auto frame = decode_notification(key, wire);
        REQUIRE(frame);
        CHECK_FALSE(frame->paged);
        CHECK(frame->code == 0);
        CHECK(frame->action_id == 0xFC);
        CHECK(frame->msg_type == kMsgTypeReply);
        CHECK(frame->body.empty());
    }
    // Salt 0 is sent as 1.
    CHECK(encrypt_status_query(key, 0) == encrypt_status_query(key, 1));
    CHECK(encrypt_status_query(key, 2) != encrypt_status_query(key, 1));
}

TEST_CASE("Jackery protocol - the rig's reply and push header shapes decode", "[jackery][protocol][unit]") {
    const SessionKey key = test_key();

    SECTION("status page 1 of 2: 80 fc 03 a0 0001 0002, a 160-byte body") {
        const std::string body(160, 'a');
        const auto frame = decode_notification(
            key, encode_frame(key, concat(paged_header(0x80, 0xFC, 3, 0xA0, 1, 2), bytes_of(body))));
        REQUIRE(frame);
        CHECK(frame->paged);
        CHECK(frame->code == 0);
        CHECK(frame->action_id == 0xFC);
        CHECK(frame->msg_type == kMsgTypeReply);
        CHECK(frame->page == 1);
        CHECK(frame->page_count == 2);
        CHECK(text_of(frame->body) == body);
    }
    SECTION("status page 2 of 2: 80 fc 03 39 0002 0002, a 57-byte body") {
        const std::string body(57, 'b');
        const auto frame = decode_notification(
            key, encode_frame(key, concat(paged_header(0x80, 0xFC, 3, 0x39, 2, 2), bytes_of(body)), 0xC3));
        REQUIRE(frame);
        CHECK(frame->paged);
        CHECK(frame->page == 2);
        CHECK(frame->page_count == 2);
        CHECK(frame->body.size() == 57);
    }
    SECTION("an unsolicited push: 00 00 04 0A {\"sltb\":2}") {
        const auto frame =
            decode_notification(key, encode_frame(key, concat(header(0x00, 0x00, 4, 0x0A), bytes_of(R"({"sltb":2})"))));
        REQUIRE(frame);
        CHECK_FALSE(frame->paged);
        CHECK(frame->code == 0);
        CHECK(frame->action_id == 0);
        CHECK(frame->msg_type == kMsgTypePush);
        CHECK(frame->page == 0);
        CHECK(frame->page_count == 0);
        CHECK(text_of(frame->body) == R"({"sltb":2})");
    }
    SECTION("a non-zero result code keeps the paged bit apart") {
        const auto frame =
            decode_notification(key, encode_frame(key, concat(paged_header(0x81, 0xFC, 3, 1, 1, 1), bytes_of("x"))));
        REQUIRE(frame);
        CHECK(frame->paged);
        CHECK(frame->code == 1);
    }
}

TEST_CASE("Jackery protocol - malformed notifications are refused", "[jackery][protocol][unit]") {
    const SessionKey key = test_key();
    const Bytes good = encode_frame(key, concat(header(0, 0, 4, 2), bytes_of("{}")));
    REQUIRE(decode_notification(key, good));

    CHECK_FALSE(decode_notification(key, Bytes(7, 0)));                          // shorter than 8 bytes
    CHECK_FALSE(decode_notification(key, Bytes(kMaxNotificationBytes + 1, 0)));  // over 512 bytes
    CHECK_FALSE(decode_notification(key, {}));

    Bytes bad_crc = good;
    bad_crc.back() ^= 0x01;
    CHECK_FALSE(decode_notification(key, bad_crc));

    // Another key: the CRC no longer holds after decryption.
    CHECK_FALSE(decode_notification(SessionKey::derive("TESTJACKERY0002", kGuid), good));

    CHECK_FALSE(decode_notification(
        key, encode_frame(key, concat(header(0, 0, 4, 2), bytes_of("{}")), 0x37, {0xDF, 0xED})));  // no DF EC prefix
    CHECK_FALSE(decode_notification(key, encode_frame(key, Bytes{0x00, 0x00, 0x04}, 0x11)));       // 3-byte header
    CHECK_FALSE(decode_notification(key, encode_frame(key, concat(header(0, 0, 4, 5), bytes_of("{}")))));  // length
    CHECK_FALSE(decode_notification(key, encode_frame(key, concat(header(0, 0, 4, 1), bytes_of("{}")))));  // length
    // Paged, but the frame ends before the page count.
    CHECK_FALSE(decode_notification(key, encode_frame(key, Bytes{0x80, 0xFC, 0x03, 0x00, 0x00, 0x01})));
    const auto paged = [&](std::uint16_t page, std::uint16_t count) {
        return decode_notification(
            key, encode_frame(key, concat(paged_header(0x80, 0xFC, 3, 1, page, count), bytes_of("x"))));
    };
    CHECK(paged(1, 1));
    CHECK(paged(64, 64));
    CHECK_FALSE(paged(0, 2));    // page 0
    CHECK_FALSE(paged(3, 2));    // page > count
    CHECK_FALSE(paged(1, 0));    // count 0
    CHECK_FALSE(paged(1, 65));   // count > 64
    CHECK_FALSE(paged(65, 65));  // count > 64
}

TEST_CASE("Jackery protocol - pages reassemble in any order and bad sequences are rejected",
          "[jackery][protocol][unit]") {
    PageAssembler a;
    using R = PageAssembler::Result;

    SECTION("in order, then take() clears") {
        CHECK(a.add(page_frame(1, 2, "{\"rb\":")) == R::Incomplete);
        CHECK(a.take().empty());  // nothing complete yet
        CHECK(a.add(page_frame(2, 2, "75}")) == R::Complete);
        CHECK(a.take() == "{\"rb\":75}");
        CHECK(a.take().empty());
    }
    SECTION("out of order") {
        CHECK(a.add(page_frame(2, 3, "c")) == R::Incomplete);
        CHECK(a.add(page_frame(3, 3, "e")) == R::Incomplete);
        CHECK(a.add(page_frame(1, 3, "a")) == R::Complete);
        CHECK(a.take() == "ace");
    }
    SECTION("a duplicate page is ignored and the first copy stays") {
        CHECK(a.add(page_frame(1, 2, "first")) == R::Incomplete);
        CHECK(a.add(page_frame(1, 2, "again")) == R::Incomplete);
        CHECK(a.add(page_frame(2, 2, "+")) == R::Complete);
        CHECK(a.take() == "first+");
    }
    SECTION("a missing page never completes; clear() starts over") {
        CHECK(a.add(page_frame(1, 3, "a")) == R::Incomplete);
        CHECK(a.add(page_frame(3, 3, "c")) == R::Incomplete);
        a.clear();
        CHECK(a.add(page_frame(2, 3, "b")) == R::Incomplete);
        CHECK(a.take().empty());
    }
    SECTION("a page count that changes mid-message is rejected and clears") {
        CHECK(a.add(page_frame(1, 2, "a")) == R::Incomplete);
        CHECK(a.add(page_frame(2, 3, "b")) == R::Rejected);
        CHECK(a.add(page_frame(2, 2, "b")) == R::Incomplete);  // the old page 1 is gone
    }
    SECTION("pages outside 1..count or over 64 are rejected") {
        CHECK(a.add(page_frame(0, 2, "a")) == R::Rejected);
        CHECK(a.add(page_frame(3, 2, "a")) == R::Rejected);
        CHECK(a.add(page_frame(1, 0, "a")) == R::Rejected);
        CHECK(a.add(page_frame(1, 65, "a")) == R::Rejected);
    }
    SECTION("8192 bytes complete; 8193 are rejected") {
        for (std::uint16_t p = 1; p <= 64; ++p) {
            CHECK(a.add(page_frame(p, 64, std::string(128, 'x'))) == (p < 64 ? R::Incomplete : R::Complete));
        }
        CHECK(a.take().size() == kMaxReplyBytes);
        CHECK(a.add(page_frame(1, 2, std::string(8000, 'x'))) == R::Incomplete);
        CHECK(a.add(page_frame(2, 2, std::string(193, 'x'))) == R::Rejected);
        CHECK(a.add(page_frame(2, 2, "y")) == R::Incomplete);  // rejected cleared page 1
    }
    SECTION("an unpaged frame is complete at once and drops a partial message") {
        CHECK(a.add(page_frame(1, 2, "partial")) == R::Incomplete);
        CHECK(a.add(unpaged_frame("{\"sltb\":2}")) == R::Complete);
        CHECK(a.take() == "{\"sltb\":2}");
        CHECK(a.add(page_frame(2, 2, "z")) == R::Incomplete);  // page 1 was dropped
    }
    SECTION("a frame after Complete drops the result nobody took") {
        CHECK(a.add(unpaged_frame("one")) == R::Complete);
        CHECK(a.add(page_frame(1, 2, "a")) == R::Incomplete);
        CHECK(a.take().empty());
    }
}

TEST_CASE("Jackery protocol - parse_properties keeps the top-level integers of an idle status",
          "[jackery][protocol][unit]") {
    // The idle reply's shape: 26 top-level integer members (synthetic values).
    const std::string idle =
        R"({"rb":75,"ip":0,"op":12,"bt":233,"it":999,"ot":57,"ec":0,"oac":0,"odc":1,"acip":0,"acov":0,"acohz":0,)"
        R"("cip":0,"cop":0,"dcip":0,"dcop":12,"usb":0,"lps":0,"lm":1,"sltb":2,"ast":0,"pm":0,"tt":0,"ss":0,"wss":0,)"
        R"("sfc":-3})";
    const auto props = parse_properties(idle);
    REQUIRE(props);
    CHECK(props->size() == 26);
    CHECK(props->at("rb") == 75);
    CHECK(props->at("bt") == 233);
    CHECK(props->at("ot") == 57);
    CHECK(props->at("it") == 999);
    CHECK(props->at("sfc") == -3);

    SECTION("whitespace, empty object, duplicates") {
        CHECK(parse_properties(" \t\r\n{ \"a\" : 1 , \"b\":2 }\n ") == JackeryProperties{{"a", 1}, {"b", 2}});
        CHECK(parse_properties("{}") == JackeryProperties{});
        CHECK(parse_properties("{ }") == JackeryProperties{});
        CHECK(parse_properties(R"({"a":1,"a":2})") == JackeryProperties{{"a", 2}});  // a later duplicate wins
    }
    SECTION("non-integer values are parsed and skipped") {
        const auto p = parse_properties(
            R"({"s":"text","f":1.5,"e":1e3,"E":2E+2,"m":5e-1,"t":true,"n":null,"x":false,"arr":[1,[2,{"k":3}],"z"],)"
            R"("obj":{"inner":7,"deep":{"d":[]}},"big":99999999999999999999,"neg":-9223372036854775808,"z":0,"ea":[]})");
        REQUIRE(p);
        CHECK(*p == JackeryProperties{{"neg", INT64_MIN}, {"z", 0}});
    }
    SECTION("string escapes decode in keys") {
        // Doubled backslashes, so each \u escape reaches the parser as six characters.
        const auto p = parse_properties(R"({"\"\\\/\b\f\n\r\t":1,)"
                                        "\"\\u0041\\u00e9\\u20AC\":2,\"\\u004a\":3}");
        REQUIRE(p);
        CHECK(p->at("\"\\/\b\f\n\r\t") == 1);
        CHECK(p->at("A\xC3\xA9\xE2\x82\xAC") == 2);
        CHECK(p->at("J") == 3);
    }
    SECTION("nesting is bounded at depth 4") {
        CHECK(parse_properties(R"({"a":{"b":{"c":{"d":1}}},"x":1})") == JackeryProperties{{"x", 1}});
        CHECK_FALSE(parse_properties(R"({"a":{"b":{"c":{"d":{"e":1}}}}})"));
        CHECK(parse_properties(R"({"a":[[[1]]]})"));
        CHECK_FALSE(parse_properties(R"({"a":[[[[1]]]]})"));
    }
    SECTION("at most 8192 bytes") {
        std::string fits = R"({"rb":1})";
        fits.append(kMaxReplyBytes - fits.size(), ' ');
        CHECK(parse_properties(fits) == JackeryProperties{{"rb", 1}});
        CHECK_FALSE(parse_properties(fits + " "));
    }
    SECTION("syntax errors and trailing bytes") {
        for (const char* bad : {"",
                                " ",
                                "[]",
                                "1",
                                "\"s\"",
                                "{",
                                "}",
                                R"({"a":1} x)",
                                R"({"a":1}})",
                                R"({"a" 1})",
                                R"({"a":1 "b":2})",
                                R"({"a":1,})",
                                R"({a:1})",
                                R"({"a":})",
                                R"({"a":)",
                                R"({"a)",
                                R"({"a":"b)",
                                "{\"a\":\"b\x01\"}",
                                R"({"a":"\x"})",
                                R"({"a":"\u12"})",
                                R"({"a":"\u12G4"})",
                                R"({"a":"\u1)",
                                R"({"a":-})",
                                R"({"a":-x})",
                                R"({"a":01})",
                                R"({"a":1.})",
                                R"({"a":1.e1})",
                                R"({"a":1e})",
                                R"({"a":1e+})",
                                R"({"a":tru})",
                                R"({"a":nul})",
                                R"({"a":fals})",
                                R"({"a":[1 2]})",
                                R"({"a":[1,]})",
                                R"({"a":[)",
                                R"({"a":x})",
                                R"({"a":{"b":1)",
                                R"({"a":-)",
                                R"({"a":"\)"}) {
            INFO("input: " << bad);
            CHECK_FALSE(parse_properties(bad));
        }
    }
}

TEST_CASE("Jackery protocol - a push merges its keys and a reply replaces the map", "[jackery][protocol][unit]") {
    JackeryProperties map = *parse_properties(R"({"rb":75,"ip":0,"oac":0})");
    merge_push(map, *parse_properties(R"({"oac":1,"sltb":2})"));
    CHECK(map == JackeryProperties{{"rb", 75}, {"ip", 0}, {"oac", 1}, {"sltb", 2}});
    merge_push(map, {});
    CHECK(map.size() == 4);
    // A reply (message type 3) replaces the whole map: the link assigns it, so a key the reply lacks is gone.
    map = *parse_properties(R"({"rb":74})");
    CHECK(map == JackeryProperties{{"rb", 74}});
}

TEST_CASE("Jackery protocol - status_from maps the drivers' keys and leaves missing ones empty",
          "[jackery][protocol][unit]") {
    const JackeryStatus full =
        status_from(*parse_properties(R"({"rb":75,"ip":120,"op":12,"bt":233,"it":999,"ot":57,"ec":4,"oac":1})"));
    CHECK(full.battery_percent == 75);
    CHECK(full.input_watts == 120);
    CHECK(full.output_watts == 12);
    CHECK(full.battery_temp_decic == 233);
    CHECK(full.time_to_full_decih == 999);
    CHECK(full.time_to_empty_decih == 57);
    CHECK(full.error_code == 4);

    const JackeryStatus some = status_from(*parse_properties(R"({"rb":5,"sltb":2})"));
    CHECK(some.battery_percent == 5);
    CHECK_FALSE(some.input_watts);
    CHECK_FALSE(some.output_watts);
    CHECK_FALSE(some.battery_temp_decic);
    CHECK_FALSE(some.time_to_full_decih);
    CHECK_FALSE(some.time_to_empty_decih);
    CHECK_FALSE(some.error_code);

    const JackeryStatus none = status_from({});
    CHECK_FALSE(none.battery_percent);
}

TEST_CASE("Jackery protocol - next_is_safe fails closed first, then applies hysteresis", "[jackery][protocol][unit]") {
    // unsafe below 20, safe again at 25.
    std::optional<bool> verdict;
    const auto step = [&](std::int64_t percent) {
        verdict = next_is_safe(verdict, percent, 20, 5);
        return *verdict;
    };
    CHECK_FALSE(step(22));  // the first frame after Connect: 22 < 25 fails closed
    CHECK(step(25));        // reaches 25: safe
    CHECK(step(20));        // safe stays safe down to the threshold
    CHECK_FALSE(step(19));  // below 20: unsafe
    CHECK_FALSE(step(22));  // unsafe stays unsafe below 25
    CHECK(step(25));

    CHECK(next_is_safe(std::nullopt, 25, 20, 5));
    CHECK_FALSE(next_is_safe(std::nullopt, 24, 20, 5));
    CHECK(next_is_safe(true, 20, 20, 0));
    CHECK_FALSE(next_is_safe(false, 19, 20, 0));
    CHECK(next_is_safe(false, 20, 20, 0));
}

TEST_CASE("Jackery protocol - serial and threshold refusals share one text", "[jackery][protocol][unit]") {
    CHECK(jackery_serial_valid(kSerial));
    CHECK(jackery_serial_valid("testjackery0001"));
    CHECK(jackery_serial_valid("0123456789abcXZ"));
    CHECK_FALSE(jackery_serial_valid(""));
    CHECK_FALSE(jackery_serial_valid("TESTJACKERY000"));    // 14
    CHECK_FALSE(jackery_serial_valid("TESTJACKERY00011"));  // 16
    CHECK_FALSE(jackery_serial_valid("TESTJACKERY 001"));
    CHECK_FALSE(jackery_serial_valid("TESTJACKERY-001"));
    CHECK_FALSE(jackery_serial_valid(std::string("TESTJACKERY") + "\xC3\xA9" + "01"));  // 15 bytes, not ASCII
    CHECK_FALSE(jackery_serial_valid("TESTJACKERY:001"));                               // between '9' and 'A'
    CHECK_FALSE(jackery_serial_valid("TESTJACKERY[001"));                               // between 'Z' and 'a'
    CHECK_FALSE(jackery_serial_valid("TESTJACKERY{001"));                               // after 'z'
    CHECK_FALSE(jackery_serial_valid("TESTJACKERY@001"));                               // before 'A'
    CHECK_FALSE(jackery_serial_valid("TESTJACKERY/001"));                               // before '0'

    CHECK(jackery_serial_upper("testJackery0001") == "TESTJACKERY0001");
    CHECK(jackery_serial_upper("") == "");

    CHECK_FALSE(jackery_config_refusal(JackeryConfig{std::string(kSerial)}));
    CHECK_FALSE(jackery_config_refusal(JackeryConfig{std::string(kSerial), 1, 0}));
    CHECK_FALSE(jackery_config_refusal(JackeryConfig{std::string(kSerial), 80, 20}));  // sum exactly 100
    CHECK(jackery_config_refusal(JackeryConfig{"short"}) == std::optional<std::string>(kSerialRefusal));
    CHECK(jackery_config_refusal(JackeryConfig{std::string(kSerial), 0, 5}) ==
          std::optional<std::string>(kUnsafeBelowRefusal));
    CHECK(jackery_config_refusal(JackeryConfig{std::string(kSerial), 100, 0}) ==
          std::optional<std::string>(kUnsafeBelowRefusal));
    CHECK(jackery_config_refusal(JackeryConfig{std::string(kSerial), 20, -1}) ==
          std::optional<std::string>(kHysteresisRefusal));
    CHECK(jackery_config_refusal(JackeryConfig{std::string(kSerial), 20, 21}) ==
          std::optional<std::string>(kHysteresisRefusal));
    CHECK(jackery_config_refusal(JackeryConfig{std::string(kSerial), 81, 20}) ==
          std::optional<std::string>(kThresholdSumRefusal));
    // The serial is checked first.
    CHECK(jackery_config_refusal(JackeryConfig{"", 0, 99}) == std::optional<std::string>(kSerialRefusal));
}
