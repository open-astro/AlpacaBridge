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

// The SVBONY SV241 Pro power box wire protocol (AlpacaCore/external/SVBONY-SV241/SV241-protocol.md, issue #3349):
// binary 6-byte requests "24 06 CMD P1 P2 CK" at 115200 8N1, fixed-length replies whose byte 2 echoes CMD and whose
// last byte is the checksum. The frame helpers are pure and run everywhere; the wire functions are Linux-only and hold
// every wait the protocol needs (decision 0005 rule 6: wire time lives in the wrapper).

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#ifndef _WIN32
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#endif

namespace alpacacore::vendor::svbony {

inline constexpr const char* kSv241SerialOwner = "SVBONY SV241";

/// The request codes (byte 2). Replies echo them.
enum class Sv241Command : std::uint8_t {
    Set = 0x01,           ///< P1 = channel, P2 = value; no reply is read (the vendor driver reads none)
    InputVoltage = 0x03,  ///< value reply: raw / 100 V
    LensTemp = 0x04,      ///< value reply: raw / 100 - 255.5 degC
    AmbientTemp = 0x05,   ///< value reply: raw / 100 - 254 degC
    Humidity = 0x06,      ///< value reply: raw / 100 - 254 %
    Power = 0x07,         ///< value reply, converted with the input voltage (sv241_power_watts)
    Status = 0x08,        ///< 14-byte output state reply
};

inline constexpr std::size_t kSv241RequestLength = 6;
inline constexpr std::size_t kSv241ValueReplyLength = 8;
inline constexpr std::size_t kSv241StatusReplyLength = 14;

/// DC1..DC5 (12 V), then "DC6" (USB-C + USB1-2, 5 V) and "DC7" (USB3-5, 5 V): Set channels 0..6.
inline constexpr int kSv241SwitchedPorts = 7;
/// Set channel of the 0-15.3 V adjustable output, and of the two dew heater PWM outputs.
inline constexpr std::uint8_t kSv241AdjustableChannel = 7;
inline constexpr std::uint8_t kSv241Pwm1Channel = 8;
inline constexpr std::uint8_t kSv241Pwm2Channel = 9;
/// The raw range of the adjustable output and both heaters.
inline constexpr int kSv241RawMax = 253;
/// The adjustable output's full scale: raw 253 is 15.3 V.
inline constexpr double kSv241AdjustableMaxVolts = 15.3;

/// The output state the Status (08) reply carries.
struct Sv241Outputs {
    std::array<bool, kSv241SwitchedPorts> ports{};  ///< DC1..DC5, USB-C+USB1-2, USB3-5; any non-zero byte is on
    int adjustable_raw = 0;                         ///< 0..253, raw * 15.3 / 253 V
    int pwm1_raw = 0;                               ///< 0..253
    int pwm2_raw = 0;                               ///< 0..253

    bool operator==(const Sv241Outputs&) const = default;
};

/// The checksum of @p n bytes: their sum % 255 (so 0x00 and 0xFF parameters give the same checksum). Requests and
/// replies use the same rule. Issue #3349 reads the vendor driver as keeping a sum of exactly 255 as 0xFF; the box
/// ignores such a request and applies it with 0x00 (rig, 2026-12-09: PWM2 to 203, `24 06 01 09 CB`).
std::uint8_t sv241_checksum(const std::uint8_t* bytes, std::size_t n);

/// The 6-byte request "24 06 CMD P1 P2 CK".
std::array<std::uint8_t, kSv241RequestLength> sv241_request(Sv241Command command, std::uint8_t p1 = 0,
                                                            std::uint8_t p2 = 0);

/// True when @p reply is a whole reply to @p command: @p length bytes, starting 0x24 and the length (as the rig's box
/// sends them, 2026-12-09), byte 2 echoing the command and a good checksum.
bool sv241_reply_valid(const std::vector<std::uint8_t>& reply, Sv241Command command, std::size_t length);

/// The big-endian int32 in bytes 3..6 of a valid 8-byte value reply; nullopt for any other reply.
std::optional<std::int32_t> sv241_parse_value(const std::vector<std::uint8_t>& reply, Sv241Command command);

/// The output state of a valid 14-byte Status reply; nullopt for any other reply.
std::optional<Sv241Outputs> sv241_parse_status(const std::vector<std::uint8_t>& reply);

/// Finds a valid reply to @p command of @p length bytes in @p bytes (a read that may carry ESP32 boot text or other
/// noise before it) and returns it; nullopt when there is none. The last such window wins.
std::optional<std::vector<std::uint8_t>> sv241_find_reply(const std::string& bytes, Sv241Command command,
                                                          std::size_t length);

/// True when @p bytes carry the text the box's ESP32 prints while it boots ("rst:", "load:", "ets ").
bool sv241_looks_like_boot_text(const std::string& bytes);

/// The banner the firmware prints at the end of its boot ("SV241Pro", "V1.3" and "2025-12-18" on the rig's box,
/// each ending CR LF), as one line: "SV241Pro V1.3 2025-12-18". Nullopt until its three lines are complete.
std::optional<std::string> sv241_parse_banner(const std::string& text);

/// The readings, in the order the driver reads them.
enum class Sv241Sensor : std::uint8_t { InputVoltage, Power, AmbientTemp, Humidity, LensTemp };
inline constexpr int kSv241Sensors = 5;

/// True when @p raw is what the box sends for @p command in the seconds after it starts, before the sensor has a
/// reading: 0 for the input voltage and the power, 25600 for the two temperatures and the humidity (2.0 degC, 2 %,
/// 0.5 degC). Seen on the rig 2026-12-09 for up to about 6 s after a boot.
bool sv241_is_startup_placeholder(Sv241Command command, std::int32_t raw);

/// How long after a boot a start-up placeholder is taken for one: past it, the value is served as read.
inline constexpr std::chrono::seconds kSv241Warmup{15};

// --- Unit conversions (the vendor driver's, issue #3349) ---

double sv241_input_volts(std::int32_t raw);
double sv241_lens_temp_c(std::int32_t raw);
double sv241_ambient_temp_c(std::int32_t raw);
double sv241_humidity_percent(std::int32_t raw);
/// The vendor's fit, (15.57 * round(raw / 100 * V, 2) + 269.39) / 1000 W, without the vendor's final rounding to a
/// whole watt. TODO(svbony): check against a known load on the rig.
double sv241_power_watts(std::int32_t raw, double input_volts);
double sv241_adjustable_volts(int raw);
/// The raw value for @p volts, rounded and clamped to 0..253.
int sv241_adjustable_raw(double volts);
/// The adjustable output is served in 0.1 V steps: 15.3 / 253 V has no finite decimal form, so ConformU (which checks
/// in decimal) finds no whole number of such steps in 0..15.3 V. A raw step is 0.06 V, so each 0.1 V value has a raw
/// value of its own that reads back as written.
inline constexpr double kSv241AdjustableServedStep = 0.1;
/// sv241_adjustable_volts() rounded to kSv241AdjustableServedStep.
double sv241_adjustable_served_volts(int raw);

/// One full reading: the five value commands and the Status reply.
struct Sv241Reading {
    double input_volts = 0.0;
    double lens_temp_c = 0.0;
    double ambient_temp_c = 0.0;
    double humidity_percent = 0.0;
    double power_watts = 0.0;
    Sv241Outputs outputs;
    /// Per Sv241Sensor: the box sent its start-up placeholder (the power also when the voltage did).
    std::array<bool, kSv241Sensors> startup{};

    bool any_startup() const {
        for (const bool s : startup) {
            if (s) return true;
        }
        return false;
    }
    /// The value of @p sensor, as served.
    double& value(Sv241Sensor sensor);
    double value(Sv241Sensor sensor) const;
};

/// What opening the port, or a reset, did to the box.
struct Sv241Boot {
    bool reset = false;      ///< the box was restarted (its outputs went back to their power-on state)
    bool boot_text = false;  ///< the ESP32's boot text was read
    std::string banner;      ///< sv241_parse_banner() of what it printed; empty when it printed none
    bool dead = false;       ///< the port went away during the reset
    int err = 0;
};

/// The outcome of one exchange on the wire.
struct Sv241Exchange {
    std::optional<std::vector<std::uint8_t>> reply;  ///< the valid reply; nullopt on silence, noise or a failed write
    bool dead = false;                               ///< the link reported a hangup or a loss errno
    int err = 0;                                     ///< the errno behind `dead`, or of a failed write
    bool boot_text = false;                          ///< what came back looks like the ESP32 booting
    std::string noise;                               ///< what came back when it was not a valid reply (for the log)
};

/// The outcome of a full reading.
struct Sv241ReadAll {
    std::optional<Sv241Reading> reading;
    bool dead = false;
    int err = 0;
    bool boot_text = false;
    std::string failure;  ///< which command failed and how, when reading is nullopt
};

#ifndef _WIN32
/**
 * @brief Open @p port_path for the SV241 without restarting it when that can be done: 8N1 raw, HUPCL off, and the
 *        line speed parked at B0 for as long as the port is open, so it is still B0 when the next open comes.
 *
 * The box is ESP32-based: while DTR and RTS are high its ESP32 is held in reset, and it boots when they drop (seen on
 * the rig, 2026-12-09). Linux's ch341 driver raises both at open() when the port's saved speed is not B0, and on any
 * change from B0 to a real speed; at B0 it leaves them low, and the CH340 keeps running at the last real rate it was
 * given. So:
 * - Saved speed B0 (the last program to hold the port was this driver): the open raises nothing, the speed stays B0,
 *   and the box is not restarted. @p boot says reset false.
 * - Any other saved speed (the box was just plugged in, or another program held the port): the open has already
 *   raised both lines. The speed is set to 115200 while they are high, they are held for kSv241ResetHold and dropped
 *   together, and the speed is parked at B0; the box restarts once, and its boot text is read until its banner is
 *   complete (or the line goes quiet). @p boot says reset true.
 * A port that has no modem lines (a pty) is opened all the same. Fails (a closed link, @p error set) as
 * util::SerialLink::open() does, or when the port goes away during the reset.
 */
util::SerialLink open_sv241_link(const std::string& port_path, util::SerialClaimKind kind, Sv241Boot* boot,
                                 std::string* error);

/// Restarts the box on an open link: the speed set to 115200 (which raises both lines), held kSv241ResetHold, both
/// dropped, the speed parked at B0 again, and the boot text read as open_sv241_link() does. For a box that does not
/// answer a quiet open (another program left B0 with the CH340 at another rate, or the box has hung).
Sv241Boot sv241_reset(util::SerialLink& link);

/// One request and its @p reply_length-byte reply: input flushed, request written, the reply read until the line
/// goes quiet (at most kSv241ReplyTimeout), then searched for a valid reply (sv241_find_reply).
Sv241Exchange sv241_exchange(util::SerialLink& link, Sv241Command command, std::size_t reply_length);

/// A Set request (no reply is read), then the settle time the box needs before a Status read shows it.
Sv241Exchange sv241_send_set(util::SerialLink& link, std::uint8_t channel, std::uint8_t value);

/// The five value reads and the Status read, in the vendor driver's order.
Sv241ReadAll sv241_read_all(util::SerialLink& link);

/// The Status read alone (a write's read-back).
Sv241Exchange sv241_read_status(util::SerialLink& link);
#endif

// The driver's retry pauses. They are driver policy, not wire deadlines, so the driver waits them out on its TaskClock
// (decision 0005 rule 1).

/// The pause between two connect handshake attempts while the box boots (the vendor driver retries every ~100 ms).
inline constexpr std::chrono::milliseconds kSv241BootRetry{100};

/// The pause between two read-backs of a write the box has not shown yet.
inline constexpr std::chrono::milliseconds kSv241ReadbackRetry{50};

/// The pause between two connect readings while the box's sensors still send their start-up placeholders.
inline constexpr std::chrono::milliseconds kSv241WarmupRetry{500};

/// How long both lines are held high before they drop, so the restart is a whole one and not a glitch.
inline constexpr std::chrono::milliseconds kSv241ResetHold{200};

/// How long one reply may take to start (the vendor driver's read timeout is 2 s; the box answers in a few ms).
inline constexpr std::chrono::milliseconds kSv241ReplyTimeout{1000};

}  // namespace alpacacore::vendor::svbony
