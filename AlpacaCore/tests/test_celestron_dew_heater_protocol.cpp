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

// Payload codec for the Celestron Smart DewHeater Controller Switch. Byte strings are captures from real hardware.

#include <alpacacore/vendor/celestron/celestron_dew_heater_protocol.h>

#include <cstdint>
#include <stdexcept>
#include <vector>

#include "catch2_compat.h"

using namespace alpacacore::vendor::celestron::dew;
using Bytes = std::vector<std::uint8_t>;

TEST_CASE("dew heater: heater status decodes the 10-byte capture", "[celestron][dewheater][unit]") {
    const Bytes p{0x01, 0x01, 0xff, 0x06, 0xe4, 0x03, 0x00, 0x00, 0xba, 0x72};
    const auto s = decode_heater_status(p);
    CHECK(s.number == 1);
    CHECK(s.is_auto);
    CHECK_FALSE(s.shorted);
    CHECK(s.level_raw == 255);
    CHECK(s.watts == Catch::Approx(17.64));
    CHECK(s.aggression == 3);
    REQUIRE(s.ring_c.has_value());
    CHECK(*s.ring_c == Catch::Approx(47.73));
}

TEST_CASE("dew heater: heater status without a thermistor has no ring temperature",
          "[celestron][dewheater][unit]") {
    const Bytes p{0x02, 0x01, 0x00, 0x00, 0x00, 0x01};
    const auto s = decode_heater_status(p);
    CHECK(s.number == 2);
    CHECK(s.is_auto);
    CHECK_FALSE(s.ring_c.has_value());
}

TEST_CASE("dew heater: mode 0xFF is shorted, not auto", "[celestron][dewheater][unit]") {
    const Bytes p{0x01, 0xff, 0x00, 0x00, 0x00, 0x01};
    const auto s = decode_heater_status(p);
    CHECK(s.shorted);
    CHECK_FALSE(s.is_auto);
}

TEST_CASE("dew heater: power port decodes the 12 V capture", "[celestron][dewheater][unit]") {
    const Bytes p{0x11, 0x01, 0x00, 0x00, 0x00, 0x2d, 0x95};
    const auto s = decode_power_port(p);
    CHECK(s.type == 1);
    CHECK(s.number == 1);
    CHECK(s.enabled);
    CHECK_FALSE(s.shorted);
    CHECK(s.watts == Catch::Approx(0.0));
    CHECK(s.volts == Catch::Approx(11.669));
}

TEST_CASE("dew heater: port id splits type and number nibbles", "[celestron][dewheater][unit]") {
    const auto a = decode_port_id(Bytes{0x01});
    CHECK(a.type == 0);
    CHECK(a.number == 1);
    const auto b = decode_port_id(Bytes{0x11});
    CHECK(b.type == 1);
    CHECK(b.number == 1);
}

TEST_CASE("dew heater: environment decodes the capture and negative temperatures", "[celestron][dewheater][unit]") {
    const auto e = decode_environment(Bytes{0x00, 0x00, 0x5a, 0x53, 0x00, 0x00, 0x48, 0x95, 0x4b});
    CHECK(e.ambient_c == Catch::Approx(23.123));
    CHECK(e.dew_point_c == Catch::Approx(18.581));
    CHECK(e.humidity_pct == 75);

    const auto n = decode_environment(Bytes{0xff, 0xff, 0xec, 0x78, 0x00, 0x00, 0x00, 0x00, 0x10});
    CHECK(n.ambient_c == Catch::Approx(-5.0));
}

TEST_CASE("dew heater: input power decodes the capture", "[celestron][dewheater][unit]") {
    const auto i = decode_input_power(Bytes{0x2d, 0x95, 0x06, 0x33, 0x00, 0x00});
    CHECK(i.volts == Catch::Approx(11.669));
    CHECK(i.amps == Catch::Approx(1.587));
    CHECK(i.voltage_status == 0);
    CHECK_FALSE(i.over_current);
}

TEST_CASE("dew heater: version with and without build", "[celestron][dewheater][unit]") {
    CHECK(decode_version(Bytes{0x01, 0x01, 0x04, 0xf6}) == "1.1.1270");
    CHECK(decode_version(Bytes{0x01, 0x00}) == "1.0");
}

TEST_CASE("dew heater: decoders reject a payload one byte short", "[celestron][dewheater][unit]") {
    CHECK_THROWS_AS(decode_heater_status(Bytes(5, 0)), std::invalid_argument);
    CHECK_THROWS_AS(decode_power_port(Bytes(6, 0)), std::invalid_argument);
    CHECK_THROWS_AS(decode_port_id(Bytes{}), std::invalid_argument);
    CHECK_THROWS_AS(decode_environment(Bytes(8, 0)), std::invalid_argument);
    CHECK_THROWS_AS(decode_input_power(Bytes(5, 0)), std::invalid_argument);
    CHECK_THROWS_AS(decode_version(Bytes(1, 0)), std::invalid_argument);
}

TEST_CASE("dew heater: percent and level conversions round trip", "[celestron][dewheater][unit]") {
    for (int p = 0; p <= 100; ++p) {
        CHECK(percent_from_level(level_from_percent(p)) == p);
    }
    CHECK(level_from_percent(10) == 26);
    CHECK(level_from_percent(50) == 128);
    CHECK(level_from_percent(0) == 0);
    CHECK(level_from_percent(100) == 255);
}
