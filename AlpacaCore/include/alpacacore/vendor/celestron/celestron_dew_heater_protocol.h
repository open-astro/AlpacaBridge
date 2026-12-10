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

#pragma once

#include <cstdint>
#include <optional>
#include <span>
#include <string>

// Payload codec for the Celestron Smart DewHeater Controller Switch (AUX device 0xBB). Pure functions over the
// payload bytes of an AUX reply; framing and transport live elsewhere. Layouts verified on real hardware.
namespace alpacacore::vendor::celestron::dew {

inline constexpr std::uint8_t kSource = 0x21;
inline constexpr std::uint8_t kIdentity = 0xBB;
inline constexpr std::uint8_t kPorts = 0x17;

enum class Cmd : std::uint8_t {
    GetInputPower = 0x00,
    GetModel = 0x05,
    GetNumberOfPorts = 0x10,
    GetPortInfo = 0x11,
    GetDhPortInfo = 0x12,
    SetPortEnabled = 0x14,
    DhEnableAuto = 0x16,
    DhEnableManual = 0x17,
    GetEnvironment = 0x18,
    GetVersion = 0xFE,
};

struct HeaterStatus {
    int number = 0;
    bool is_auto = false;
    bool shorted = false;
    int level_raw = 0;  // 0..255
    double watts = 0.0;
    int aggression = 0;
    std::optional<double> ring_c;  // present only in the 10-byte form
};

struct PowerPortStatus {
    int type = 0;
    int number = 0;
    bool enabled = false;
    bool shorted = false;
    double watts = 0.0;
    double volts = 0.0;
};

struct Environment {
    double ambient_c = 0.0;
    double dew_point_c = 0.0;
    int humidity_pct = 0;
};

struct InputPower {
    double volts = 0.0;
    double amps = 0.0;
    int voltage_status = 0;
    bool over_current = false;
};

// GET_PORT_INFO byte 0: high nibble is the port type, low nibble the port number.
struct PortId {
    int type = 0;
    int number = 0;
};

// Each decoder throws std::invalid_argument when the payload is shorter than the layout needs.
HeaterStatus decode_heater_status(std::span<const std::uint8_t> payload);
PowerPortStatus decode_power_port(std::span<const std::uint8_t> payload);
PortId decode_port_id(std::span<const std::uint8_t> payload);
Environment decode_environment(std::span<const std::uint8_t> payload);
InputPower decode_input_power(std::span<const std::uint8_t> payload);
// "major.minor", or "major.minor.build" when the build number follows.
std::string decode_version(std::span<const std::uint8_t> payload);

// Heater level is 0..255 on the wire. Both round to nearest.
int level_from_percent(int percent);
int percent_from_level(int level);

}  // namespace alpacacore::vendor::celestron::dew
