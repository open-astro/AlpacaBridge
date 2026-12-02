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

#include <alpacacore/vendor/celestron/celestron_dew_heater_protocol.h>

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace alpacacore::vendor::celestron::dew {

namespace {

void require(std::span<const std::uint8_t> p, std::size_t n, const char* what) {
    if (p.size() < n) {
        throw std::invalid_argument(std::string(what) + ": payload too short");
    }
}

int u16(std::span<const std::uint8_t> p, std::size_t i) { return (p[i] << 8) | p[i + 1]; }

double s32_milli(std::span<const std::uint8_t> p, std::size_t i) {
    const std::uint32_t v = (static_cast<std::uint32_t>(p[i]) << 24) | (static_cast<std::uint32_t>(p[i + 1]) << 16) |
                            (static_cast<std::uint32_t>(p[i + 2]) << 8) | static_cast<std::uint32_t>(p[i + 3]);
    return static_cast<std::int32_t>(v) / 1000.0;
}

}  // namespace

HeaterStatus decode_heater_status(std::span<const std::uint8_t> p) {
    require(p, 6, "heater status");
    HeaterStatus s;
    s.number = p[0];
    s.shorted = p[1] == 0xFF;
    s.is_auto = p[1] == 1;
    s.level_raw = p[2];
    s.watts = u16(p, 3) / 100.0;
    s.aggression = p[5];
    if (p.size() == 10) {
        s.ring_c = s32_milli(p, 6);
    }
    return s;
}

PowerPortStatus decode_power_port(std::span<const std::uint8_t> p) {
    require(p, 7, "power port");
    PowerPortStatus s;
    s.type = p[0] >> 4;
    s.number = p[0] & 0x0F;
    s.enabled = p[1] != 0;
    s.shorted = p[2] != 0;
    s.watts = u16(p, 3) / 100.0;
    s.volts = u16(p, 5) / 1000.0;
    return s;
}

PortId decode_port_id(std::span<const std::uint8_t> p) {
    require(p, 1, "port id");
    return PortId{p[0] >> 4, p[0] & 0x0F};
}

Environment decode_environment(std::span<const std::uint8_t> p) {
    require(p, 9, "environment");
    return Environment{s32_milli(p, 0), s32_milli(p, 4), p[8]};
}

InputPower decode_input_power(std::span<const std::uint8_t> p) {
    require(p, 6, "input power");
    return InputPower{u16(p, 0) / 1000.0, u16(p, 2) / 1000.0, static_cast<std::int8_t>(p[4]), p[5] != 0};
}

std::string decode_version(std::span<const std::uint8_t> p) {
    require(p, 2, "version");
    std::string v = std::to_string(p[0]) + "." + std::to_string(p[1]);
    if (p.size() >= 4) {
        v += "." + std::to_string(u16(p, 2));
    }
    return std::string(std::move(v));
}

int level_from_percent(int percent) {
    const int pc = std::clamp(percent, 0, 100);
    return (pc * 255 * 2 + 100) / 200;
}

int percent_from_level(int level) {
    const int l = std::clamp(level, 0, 255);
    return (l * 100 * 2 + 255) / 510;
}

}  // namespace alpacacore::vendor::celestron::dew
