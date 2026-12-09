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

// The SVBONY SV241 frame helpers, against the frames issue #3349 lists from the vendor's ASCOM driver.

#include <alpacacore/vendor/svbony/svbony_sv241_protocol_wrapper.h>

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "catch2_compat.h"

namespace {

namespace sv = alpacacore::vendor::svbony;
using Bytes = std::vector<std::uint8_t>;

Bytes frame(sv::Sv241Command command, std::uint8_t p1 = 0, std::uint8_t p2 = 0) {
    const auto f = sv::sv241_request(command, p1, p2);
    return Bytes(f.begin(), f.end());
}

Bytes with_checksum(Bytes b) {
    b.push_back(sv::sv241_checksum(b.data(), b.size()));
    return b;
}

std::string as_string(const Bytes& b) { return std::string(b.begin(), b.end()); }

}  // namespace

// Falsified by: svbony_sv241_protocol_wrapper.cpp sv241_checksum() reducing % 256 (DC1 on would end 2A, not 2B).
TEST_CASE("SVBONY SV241 frames - the vendor driver's requests", "[svbony][sv241][unit]") {
    using C = sv::Sv241Command;
    CHECK(frame(C::InputVoltage) == Bytes{0x24, 0x06, 0x03, 0x00, 0x00, 0x2D});
    CHECK(frame(C::LensTemp) == Bytes{0x24, 0x06, 0x04, 0x00, 0x00, 0x2E});
    CHECK(frame(C::AmbientTemp) == Bytes{0x24, 0x06, 0x05, 0x00, 0x00, 0x2F});
    CHECK(frame(C::Humidity) == Bytes{0x24, 0x06, 0x06, 0x00, 0x00, 0x30});
    CHECK(frame(C::Power) == Bytes{0x24, 0x06, 0x07, 0x00, 0x00, 0x31});
    CHECK(frame(C::Status) == Bytes{0x24, 0x06, 0x08, 0x00, 0x00, 0x32});
    // Worked examples in the issue: DC1 on and off share a checksum, USB3-5 on, the adjustable output to 15.3 V.
    CHECK(frame(C::Set, 0x00, 0xFF) == Bytes{0x24, 0x06, 0x01, 0x00, 0xFF, 0x2B});
    CHECK(frame(C::Set, 0x00, 0x00) == Bytes{0x24, 0x06, 0x01, 0x00, 0x00, 0x2B});
    CHECK(frame(C::Set, 0x06, 0xFF) == Bytes{0x24, 0x06, 0x01, 0x06, 0xFF, 0x31});
    CHECK(frame(C::Set, 0x07, 0xFD) == Bytes{0x24, 0x06, 0x01, 0x07, 0xFD, 0x30});
}

// Falsified by: svbony_sv241_protocol_wrapper.cpp sv241_checksum() keeping a sum of exactly 255 as 0xFF.
TEST_CASE("SVBONY SV241 frames - a sum of 255 is 0", "[svbony][sv241][unit]") {
    // The rig (2026-12-09): `24 06 01 09 CB FF` (PWM2 to 203) was ignored, `24 06 01 09 CB 00` applied.
    const std::array<std::uint8_t, 5> exact{0x24, 0x06, 0x01, 0x09, 0xCB};
    CHECK(sv::sv241_checksum(exact.data(), exact.size()) == 0x00);
    const std::array<std::uint8_t, 2> over{0xFF, 0x01};  // 256 % 255
    CHECK(sv::sv241_checksum(over.data(), over.size()) == 0x01);
    const std::array<std::uint8_t, 3> twice{0xFF, 0xFF, 0x00};  // 510 % 255
    CHECK(sv::sv241_checksum(twice.data(), twice.size()) == 0x00);
}

TEST_CASE("SVBONY SV241 frames - the adjustable output's raw scale", "[svbony][sv241][unit]") {
    CHECK(sv::sv241_adjustable_raw(12.0) == 0xC6);  // the issue's example
    CHECK(sv::sv241_adjustable_raw(15.3) == 253);
    CHECK(sv::sv241_adjustable_raw(0.0) == 0);
    CHECK(sv::sv241_adjustable_raw(99.0) == 253);  // clamped
    CHECK(sv::sv241_adjustable_raw(-1.0) == 0);
    CHECK(sv::sv241_adjustable_volts(253) == Catch::Approx(15.3));
    CHECK(sv::sv241_adjustable_volts(0xC6) == Catch::Approx(198 * 15.3 / 253));
    for (int raw = 0; raw <= 253; ++raw) CHECK(sv::sv241_adjustable_raw(sv::sv241_adjustable_volts(raw)) == raw);
}

// Falsified by: svbony_sv241_protocol_wrapper.cpp sv241_adjustable_served_volts() without its rounding, or a served
// step that two 0.1 V values share a raw value under.
TEST_CASE("SVBONY SV241 frames - every 0.1 V step of the adjustable output reads back as written",
          "[svbony][sv241][unit]") {
    CHECK(sv::kSv241AdjustableServedStep == 0.1);
    CHECK(std::lround(sv::kSv241AdjustableMaxVolts / sv::kSv241AdjustableServedStep) == 153);
    int previous = -1;
    for (int tenths = 0; tenths <= 153; ++tenths) {
        const double volts = tenths / 10.0;
        const int raw = sv::sv241_adjustable_raw(volts);
        CHECK(raw > previous);
        previous = raw;
        CHECK(sv::sv241_adjustable_served_volts(raw) == Catch::Approx(volts).margin(1e-9));
    }
    CHECK(sv::sv241_adjustable_served_volts(0xC6) == Catch::Approx(12.0));  // 11.97 V
}

// Falsified by: svbony_sv241_protocol_wrapper.cpp big_endian_int32() reading bytes 3..6 little-endian.
TEST_CASE("SVBONY SV241 replies - value replies are big-endian", "[svbony][sv241][unit]") {
    using C = sv::Sv241Command;
    const Bytes volts = with_checksum({0x24, 0x08, 0x03, 0x00, 0x00, 0x04, 0xCE});  // 1230
    CHECK(sv::sv241_parse_value(volts, C::InputVoltage) == 1230);
    CHECK(sv::sv241_input_volts(1230) == Catch::Approx(12.30));
    // A reply to another command, a bad checksum and a short reply are no value.
    CHECK_FALSE(sv::sv241_parse_value(volts, C::Power).has_value());
    Bytes bad = volts;
    bad.back() ^= 0x01;
    CHECK_FALSE(sv::sv241_parse_value(bad, C::InputVoltage).has_value());
    CHECK_FALSE(sv::sv241_parse_value(Bytes(volts.begin(), volts.end() - 1), C::InputVoltage).has_value());
    // Bytes 0 and 1 are 0x24 and the length, as the rig's box sends them.
    CHECK_FALSE(
        sv::sv241_parse_value(with_checksum({0x00, 0x00, 0x03, 0x00, 0x00, 0x04, 0xCE}), C::InputVoltage).has_value());
    CHECK_FALSE(
        sv::sv241_parse_value(with_checksum({0x24, 0x0E, 0x03, 0x00, 0x00, 0x04, 0xCE}), C::InputVoltage).has_value());
}

// Falsified by: svbony_sv241_protocol_wrapper.cpp sv241_reply_valid() without its byte 0 and 1 check.
TEST_CASE("SVBONY SV241 replies - the rig's replies parse", "[svbony][sv241][unit]") {
    using C = sv::Sv241Command;
    // Read from the rig's box, 2026-12-09.
    CHECK(sv::sv241_parse_value({0x24, 0x08, 0x03, 0x00, 0x00, 0x04, 0xD3, 0x07}, C::InputVoltage) == 1235);
    CHECK(sv::sv241_parse_value({0x24, 0x08, 0x05, 0x00, 0x00, 0x6D, 0x1B, 0xB9}, C::AmbientTemp) == 27931);
    const auto out =
        sv::sv241_parse_status({0x24, 0x0E, 0x08, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x50, 0x91});
    REQUIRE(out.has_value());
    for (const bool on : out->ports) CHECK(on);  // the box sends 01 for on
    CHECK(out->pwm2_raw == 80);
}

// Falsified by: svbony_sv241_protocol_wrapper.cpp sv241_parse_banner() returning the model line before the other two
// are complete.
TEST_CASE("SVBONY SV241 boot - the banner", "[svbony][sv241][unit]") {
    const std::string boot =
        "ets Jun  8 2016 00:22:57\r\n\r\nrst:0x1 (POWERON_RESET),boot:0x13\r\nentry 0x400805e4\r\n"
        "NVS Free_number: 602\nSPIFFS Partition - Address: 0x290000, Size: 1408 KB\n";
    CHECK(sv::sv241_looks_like_boot_text(boot));
    CHECK_FALSE(sv::sv241_parse_banner(boot).has_value());
    CHECK_FALSE(sv::sv241_parse_banner(boot + "SV241Pro\r\nV1.3\r\n2025-12").has_value());
    CHECK(sv::sv241_parse_banner(boot + "SV241Pro\r\nV1.3\r\n2025-12-18\r\n") == "SV241Pro V1.3 2025-12-18");
    CHECK(sv::sv241_parse_banner(std::string("SV241\x01Pro\nV2\nX\n")) == "SV241?Pro V2 X");
}

// Falsified by: svbony_sv241_protocol_wrapper.cpp sv241_is_startup_placeholder() missing the 25600 of the climate
// readings.
TEST_CASE("SVBONY SV241 boot - the start-up placeholders", "[svbony][sv241][unit]") {
    using C = sv::Sv241Command;
    CHECK(sv::sv241_is_startup_placeholder(C::InputVoltage, 0));
    CHECK(sv::sv241_is_startup_placeholder(C::Power, 0));
    for (const C c : {C::AmbientTemp, C::Humidity, C::LensTemp}) {
        CHECK(sv::sv241_is_startup_placeholder(c, 25600));
        CHECK_FALSE(sv::sv241_is_startup_placeholder(c, 27931));
        CHECK_FALSE(sv::sv241_is_startup_placeholder(c, 0));
    }
    CHECK_FALSE(sv::sv241_is_startup_placeholder(C::InputVoltage, 1235));
    CHECK_FALSE(sv::sv241_is_startup_placeholder(C::Status, 0));
}

TEST_CASE("SVBONY SV241 replies - the status reply", "[svbony][sv241][unit]") {
    // DC1 on, DC3 on (a non-FF on byte), DC7 on; adjustable 0xC6, PWM1 100, PWM2 0xFE (out of range, clamped).
    const Bytes status = with_checksum({0x24, 0x0E, 0x08, 0xFF, 0x00, 0x01, 0x00, 0x00, 0x00, 0xFF, 0xC6, 0x64, 0xFE});
    const auto out = sv::sv241_parse_status(status);
    REQUIRE(out.has_value());
    CHECK(out->ports == std::array<bool, 7>{true, false, true, false, false, false, true});
    CHECK(out->adjustable_raw == 0xC6);
    CHECK(out->pwm1_raw == 100);
    CHECK(out->pwm2_raw == 253);
    CHECK_FALSE(sv::sv241_parse_status(Bytes(status.begin(), status.end() - 1)).has_value());
}

TEST_CASE("SVBONY SV241 replies - the vendor's unit conversions", "[svbony][sv241][unit]") {
    CHECK(sv::sv241_lens_temp_c(27400) == Catch::Approx(18.5));
    CHECK(sv::sv241_ambient_temp_c(27400) == Catch::Approx(20.0));
    CHECK(sv::sv241_humidity_percent(29900) == Catch::Approx(45.0));
    // (15.57 * round(2.50 * 12.30, 2) + 269.39) / 1000
    CHECK(sv::sv241_power_watts(250, 12.30) == Catch::Approx((15.57 * 30.75 + 269.39) / 1000.0));
}

// Falsified by: svbony_sv241_protocol_wrapper.cpp sv241_find_reply() taking the first valid window (two replies in
// one read give the older value).
TEST_CASE("SVBONY SV241 replies - a reply after noise is found", "[svbony][sv241][unit]") {
    using C = sv::Sv241Command;
    const Bytes volts = with_checksum({0x24, 0x08, 0x03, 0x00, 0x00, 0x04, 0xCE});
    const std::string boot = "ets Jun  8 2016 00:22:57\r\nrst:0x1 (POWERON_RESET)\r\n";
    const auto found = sv::sv241_find_reply(boot + as_string(volts), C::InputVoltage, sv::kSv241ValueReplyLength);
    REQUIRE(found.has_value());
    CHECK(*found == volts);
    CHECK_FALSE(sv::sv241_find_reply(boot, C::InputVoltage, sv::kSv241ValueReplyLength).has_value());
    CHECK(sv::sv241_looks_like_boot_text(boot));
    CHECK_FALSE(sv::sv241_looks_like_boot_text(as_string(volts)));
    // Two replies: the later one wins.
    const Bytes later = with_checksum({0x24, 0x08, 0x03, 0x00, 0x00, 0x04, 0xD0});
    const auto last = sv::sv241_find_reply(as_string(volts) + as_string(later), C::InputVoltage, 8);
    REQUIRE(last.has_value());
    CHECK(sv::sv241_parse_value(*last, C::InputVoltage) == 1232);
}

// Falsified by: svbony_sv241_protocol_wrapper.cpp sensor_field() returning the ambient temperature for the humidity.
TEST_CASE("SVBONY SV241 replies - a reading's sensors by name", "[svbony][sv241][unit]") {
    sv::Sv241Reading r;
    r.input_volts = 12.0;
    r.power_watts = 3.0;
    r.ambient_temp_c = 20.0;
    r.humidity_percent = 45.0;
    r.lens_temp_c = 18.5;
    const sv::Sv241Reading& c = r;
    CHECK(c.value(sv::Sv241Sensor::InputVoltage) == 12.0);
    CHECK(c.value(sv::Sv241Sensor::Power) == 3.0);
    CHECK(c.value(sv::Sv241Sensor::AmbientTemp) == 20.0);
    CHECK(c.value(sv::Sv241Sensor::Humidity) == 45.0);
    CHECK(c.value(sv::Sv241Sensor::LensTemp) == 18.5);
    r.value(sv::Sv241Sensor::Humidity) = 50.0;
    r.value(sv::Sv241Sensor::LensTemp) = 10.0;
    CHECK(r.humidity_percent == 50.0);
    CHECK(r.lens_temp_c == 10.0);
}
