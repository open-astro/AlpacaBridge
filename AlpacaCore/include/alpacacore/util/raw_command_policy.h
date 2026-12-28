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

// Raw CommandBlind / CommandBool / CommandString policy for the telescope drivers that forward a client's string to
// the mount (#2818). Each protocol has one read-only allow-list, built from its protocol document; every command not
// on it is refused with InvalidOperation unless the device's "Allow raw motion commands" setting is on. The lists
// match exact commands, never prefixes: a prefix such as ":G" would pass ":GLS#:MS2#", which the mount splits on '#'
// and runs as two commands. The check does no I/O and takes no lock; a driver calls it after its connection check and
// before it sends anything, and sends the string it returns.

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <string>
#include <string_view>

namespace alpacacore::util {

/// The wire protocols whose drivers forward Command* strings.
enum class RawCommandProtocol : std::uint8_t {
    Ioptron,           ///< iOptron RS-232 command language v3.10
    ZwoAm,             ///< ZWO AM serial protocol v2.1 and the documented extensions
    OnStep,            ///< OnStepX command reference and OnStep 4.24 Command.ino (LX200 superset)
    SkyWatcherDirect,  ///< Sky-Watcher motor controller command set
    NexStar,           ///< Celestron NexStar hand-controller protocol
    SynScan,           ///< Sky-Watcher SynScan hand-controller protocol v3.3
};

/// The member names the refusal text uses.
inline constexpr std::string_view kCommandBlindMember = "CommandBlind";
inline constexpr std::string_view kCommandBoolMember = "CommandBool";
inline constexpr std::string_view kCommandStringMember = "CommandString";

namespace raw_command_detail {

inline bool is_plain_ascii(std::string_view s) {
    return std::all_of(s.begin(), s.end(), [](char c) {
        const auto u = static_cast<unsigned char>(c);
        return u > 0x20 && u < 0x7F;  // no space, no control byte, no high byte
    });
}

template <std::size_t N>
bool in(const std::array<std::string_view, N>& set, std::string_view s) {
    return std::find(set.begin(), set.end(), s) != set.end();
}

// An LX200-style body between one leading ':' and one trailing '#', either of which the client may leave out (the
// ZWO and OnStep wrappers add both). nullopt when the string holds another ':' or '#' (two commands), or a space,
// control or high byte.
inline std::optional<std::string_view> lx200_body(std::string_view command) {
    if (!command.empty() && command.front() == ':') command.remove_prefix(1);
    if (!command.empty() && command.back() == '#') command.remove_suffix(1);
    if (command.empty() || !is_plain_ascii(command)) return std::nullopt;
    if (command.find_first_of(":#") != std::string_view::npos) return std::nullopt;
    return command;
}

// iOptron RS-232 Command Language v3.10 (AlpacaCore/external/iOptron/RS-232_Command_Language2014V310.md). Every
// documented read takes no argument, so the list is whole commands. Every write is :S*, :R*, :M*, :m*, :q*, :Q#,
// :Z*, :C* or :ST*; no :G command writes. :FW3# is not in the document and stays off.
inline constexpr std::array<std::string_view, 17> kIoptronReads = {
    "GLS",        // :GLS# longitude, latitude and status (doc line 46)
    "GUT",        // :GUT# time and UTC offset (110)
    "GEP",        // :GEP# RA/Dec and pier side (134)
    "GAC",        // :GAC# altitude and azimuth (165)
    "GTR",        // :GTR# tracking rate (185)
    "GPC",        // :GPC# parking position (200)
    "GSR",        // :GSR# max slewing speed (218)
    "GAL",        // :GAL# altitude limit (232)
    "AG",         // :AG# guiding rate (248)
    "GMT",        // :GMT# meridian treatment (268)
    "GGF",        // :GGF# guiding filter (286)
    "GPE",        // :GPE# PEC integrity (303)
    "GPR",        // :GPR# PEC recording status (318)
    "QAP",        // :QAP# positions for the last-set RA/Dec, a pure query (841)
    "FW1",        // :FW1# main board and hand controller firmware (947)
    "FW2",        // :FW2# motor board firmware (963)
    "MountInfo",  // :MountInfo# model code (967)
};

// ZWO AM serial protocol v2.1 (AlpacaCore/external/ZWO/AM/ZWO_Mount_communication_protocol_v2.1.md), its
// unofficial extension (..._unofficial_extended.md) and Undocumented Serial Commands.md. Case-sensitive: :Gh (homed)
// and :GH (DST), :Gd and :GD, :Gr and :GR are different commands.
inline constexpr std::array<std::string_view, 40> kZwoAmReads = {
    "GC",   "GL",   "GS",   "GH",            // v2.1 p.9 date and time
    "GG",   "Gt",   "Gg",   "Gm",            // v2.1 p.10-11 offset, site, pier side
    "Gr",   "Gd",   "GR",   "GD",            // v2.1 p.11-12 target and current RA/Dec
    "GZ",   "GA",                            // v2.1 p.13 azimuth, altitude
    "GT",   "GAT",  "Ggr",  "GTa",           // v2.1 p.16-19 tracking, guide rate, meridian behaviour
    "GU",                                    // v2.1 p.19-20 status
    "Gps",                                   // v2.1 p.22 park status
    "GLC",  "GLD",  "GLL",                   // v2.1 p.23-24 limit reads
    "GMGE", "GMTI", "GMeq", "GMEQ", "GMZA",  // v2.1 p.24-25 compound gets
    "Gh",                                    // v2.1 p.25-26 homed
    "GB1",                                   // v2.1 p.26 Bluetooth name
    "GVP",  "GMI",                           // v2.1 p.1 model (GMI is its v1.0 name); extension p.19
    "GV",   "GVT",  "GBu",                   // extension p.18-20 version, compile time, buzzer mode
    "GMA",  "GLH",  "GRl",                   // undocumented: serial, limit, rate readbacks the ZWO ASCOM driver polls
    "GFD1", "GFR1",                          // undocumented, polled by the ZWO ASCOM driver
};

// OnStep, both firmwares. "ref:" cites the OnStepX command reference (AlpacaCore/external/OnStep/COMMAND_REFERENCE.md,
// at the commit pinned in its README). OnStep 4.x has no command reference; its commands are documented only in the
// firmware source, which is cited here and not vendored (#2859): "C4:" is OnStep 4.24 Command.ino and "F4:" its
// Features.ino, both at the release-4.24 tip 285e196a:
//   https://github.com/hjd1964/OnStep/blob/285e196a1bf48ea8064904d237d8887052fe0d51/Command.ino
//   https://github.com/hjd1964/OnStep/blob/285e196a1bf48ea8064904d237d8887052fe0d51/Features.ino
// Every :G read is listed whole, never as a prefix. Three gets have side effects and are left off: :GX09# resets and
// :GX0E# advances the alignment-upload star index (ref:354, 359; C4:886, 891), and on 4.x :GXFA# resets its
// worst-loop-time counter (C4:1052). :GXAa,p# (axis a, parameter p >= 1, ref:790) is left off too: the reference does
// not bound p. Focuser :F* and rotator :r* commands are refused through the telescope: their read and write forms
// share prefixes (:FA# reads, :FA1# selects a focuser).
inline constexpr std::array<std::string_view, 205> kOnStepGets = {
    "GA",     "GAH",    "GB",     "Ga",     "GaH",    "Gal",  // altitude, baud: ref:153,200-201,289-290; C4:478-494
    "GC",     "Gc",     "GD",     "GDH",    "GDe",            // date, Dec: ref:154-155,202-203; C4:497-536
    "Gd",     "GdH",    "Gde",    "GE",     "GG",             // target Dec, error: ref:91,156,287-288; C4:540-577
    "Gg",     "GgH",    "Gh",     "GL",     "GLH",    "GLa",  // site, horizon, time: ref:157-160,454; C4:583-609
    "GM",     "GN",     "GO",     "GP",     "Gm",     "Go",   // sites, pier: ref:161-164,455,478; C4:614-633
    "GR",     "GRH",    "GRa",    "Gr",     "GrH",    "Gra",  // RA, target RA: ref:204-205,285-286; C4:637-670
    "GS",     "GSH",    "GSa",    "GT",     "Gt",     "GtH",  // sidereal, rate, site: ref:165-168,206; C4:674-698
    "GU",     "Gu",     "Gv",     "GW",     "Gw",             // status, elevation: ref:169,479-482; C4:708-842
    "GVC",    "GVD",    "GVH",    "GVM",    "GVN",    "GVP",  "GVT",  // firmware: ref:127-133; C4:822-830
    "GZ",     "GZH",    "Gz",     "GzH",                              // azimuth: ref:207-208,291-292; C4:1089
    "GX00",   "GX01",   "GX02",   "GX03",   "GX04",   "GX05",         // alignment model: ref:341-346; C4:867
    "GX06",   "GX07",   "GX08",   "GX0a",   "GX0b",   "GX0c",         // alignment model: ref:347-352; C4:867
    "GX0d",   "GX0A",   "GX0B",   "GX0C",   "GX0D",                   // uploaded star: ref:353-358; C4:887-890
    "GX40",   "GX41",   "GX42",   "GX43",   "GX44",   "GX45",         // axis angles, encoders: ref:211-216; C4:895
    "GX49",   "GX80",   "GX81",   "GX89",                             // rate, UT1: ref:170-172; C4:901-905
    "GX90",   "GX91",   "GX92",   "GX93",   "GX94",   "GX95",  // guiding, slew, pier: ref:374-377,396,579; C4:913
    "GX96",   "GX97",   "GX98",   "GX99",   "GX9A",   "GX9B",  // pier, rotator: ref:134-135,378-380,725; C4:913
    "GX9C",   "GX9D",   "GX9E",   "GX9F",                      // ambient (9D 4.x only): ref:136-138; C4:913
    "GXA1",   "GXA2",   "GXA3",   "GXA4",   "GXA5",   "GXA6",  // 4.x axis settings: C4:947
    "GXA1,0", "GXA2,0", "GXA3,0", "GXA4,0", "GXA5,0",          // axis parameter count: ref:792
    "GXA6,0", "GXA7,0", "GXA8,0", "GXA9,0",                    // axis parameter count: ref:792
    "GXA1,M", "GXA2,M", "GXA3,M", "GXA4,M", "GXA5,M",          // motor name: ref:791
    "GXA6,M", "GXA7,M", "GXA8,M", "GXA9,M",                    // motor name: ref:791
    "GXE1",   "GXE2",   "GXE3",   "GXE4",   "GXE5",   "GXE6",  // settings: ref:217-218,580; C4:1000
    "GXE7",   "GXE8",   "GXE9",   "GXEA",   "GXEB",   "GXEC",  // limits: ref:456-457,460-461,581-582; C4:1000
    "GXED",   "GXEE",   "GXEF",   "GXEG",   "GXEH",   "GXEI",  // limits, mode: ref:219-221,462-464; C4:1000
    "GXEJ",   "GXEM",   "GXEe",   "GXEw",                      // limits, mount: ref:222,458-459,465; C4:1000
    "GXF0",   "GXF1",   "GXF2",   "GXF3",   "GXF4",   "GXF6",  // debug, step rate: ref:223-224; C4:1040
    "GXF7",   "GXF8",   "GXF9",   "GXFB",   "GXFC",            // debug: C4:1040
    "GXFE",   "GXFF",   "GXFG",                                // debug, index: ref:226-227; C4:1040
    "GXS1",   "GXS2",   "GXS3",   "GXS4",   "GXS5",   "GXS6",  // servo: ref:793
    "GXS7",   "GXS8",   "GXS9",   "GXTD",   "GXTR",            // servo, rate offsets: ref:209-210,793
    "GXSG1",  "GXSG2",  "GXSG3",  "GXSG4",  "GXSG5",           // StallGuard: ref:235
    "GXSG6",  "GXSG7",  "GXSG8",  "GXSG9",                     // StallGuard: ref:235
    "GXU1",   "GXU2",   "GXU3",   "GXU4",   "GXU5",   "GXU6",  // driver status: ref:678,726,794; C4:965
    "GXU7",   "GXU8",   "GXU9",                                // driver status: ref:678,794
    "GXX1",   "GXX2",   "GXX3",   "GXX4",   "GXX5",   "GXX6",  // features: ref:759; C4:1077, F4:61
    "GXX7",   "GXX8",   "GXY0",   "GXY1",   "GXY2",   "GXY3",  // features: ref:752-759; C4:1077-1080, F4:61-88
    "GXY4",   "GXY5",   "GXY6",   "GXY7",   "GXY8",            // features: ref:753; C4:1080, F4:88
};
// The size above is written by hand: too few initializers would pad the list with empty entries, so refuse that.
static_assert(std::none_of(kOnStepGets.begin(), kOnStepGets.end(), [](std::string_view s) { return s.empty(); }),
              "kOnStepGets has an empty entry: its declared size is larger than its list");
inline constexpr std::array<std::string_view, 13> kOnStepOtherReads = {
    "D",    "A?",               // Goto: distance bars, alignment status
    "h?",                       // Home: home and park status
    "W?",                       // Site: selected site
    "%BD",  "%BR",              // Mount: backlash reads
    "$QZ?",                     // PEC status
    "VH",   "VR",  "VS", "VW",  // PEC index, rate, steps, worm
    "L?",   "LI",               // Library: free records, record info (never :LR#, which advances)
};
inline constexpr std::size_t kOnStepMaxCommand = 80;  // the firmware's command buffer ("Protocol Basics")

// Sky-Watcher motor controller command set (AlpacaCore/external/SynScan/SkyWatcher_Motor_Controller_Command_Set.md,
// section 5): ':' + one case-sensitive letter + channel '1' or '2' + data + CR. A second ':' restarts the frame (doc
// line 61), so ":j1:J1" runs :J1. The inquiries take no data, except the extended inquiry 'q', which is allowed only
// with the two data values the driver uses. 's' (steps per worm) is not in the document: the driver and INDI's
// skywatcherAPI send it as a read (#306).
inline constexpr std::string_view kSkyWatcherInquiries = "abcdefghijns";
// a CPR (doc 371), b timer frequency (386), c brake status (401), d axis position (521), e board version (536),
// f status (476), g high-speed ratio (491), h goto target (416), i step period (431), j position (446),
// n break point (461), s steps per worm (driver, INDI)
inline constexpr std::array<std::string_view, 2> kSkyWatcherExtendedInquiries = {
    "010000",  // feature inquiry (doc 596; EQMod)
    "000000",  // home indexer read (EQMod)
};

// Celestron NexStar (AlpacaCore/external/Celestron/nexstar_protocol_reference.md) and SynScan v3.3
// (AlpacaCore/external/SynScan/synscanserialcommunicationprotocol_version33.md): one ASCII letter with binary
// arguments, no terminator. The first byte fixes the whole length, so a string of any other length is refused,
// which also refuses two commands in one string. The single-byte reads:
// E e (RA/Dec), Z z (Az/Alt), t (tracking mode), w (location), h (time), V (version), m (model), J (alignment
// complete), L (goto in progress), p (pier side). NexStar ref:41-46, 76, 168-170, 189-195; SynScan doc:35-52,
// 152-154, 312-324, 347-349, 381-383, 393-401, 411-413. K + one byte is the echo (NexStar ref:191, SynScan doc:387).
inline constexpr std::string_view kHandsetSingleByteReads = "EeZztwhVmJLp";

// NexStar 'P' pass-through: P len dest cmd d1 d2 d3 resp_len (ref:235-248). A documented read sends no data (len 1,
// d1..d3 zero) and expects 1 to 4 reply bytes; a zero-data command can still move the mount (0x0B level start, 0x19
// seek index) or change a setting (PEC record, cord wrap), so the command byte must be on the list for its device.
inline bool nexstar_passthrough_read(unsigned char dest, unsigned char cmd) {
    if (cmd == 0xFE) return true;  // GET_VER, shared by every device (ref:229, 313-316, 607)
    constexpr std::array<unsigned char, 16> kMotor = {0x01, 0x0E, 0x12, 0x13, 0x15, 0x18, 0x21, 0x23,
                                                      0x27, 0x3B, 0x3C, 0x40, 0x41, 0x47, 0xFC, 0xFE};  // ref:337-593
    constexpr std::array<unsigned char, 11> kGps = {0x01, 0x02, 0x03, 0x04, 0x07, 0x08,
                                                    0x33, 0x36, 0x37, 0xA0, 0x55};  // ref:620-646
    constexpr std::array<unsigned char, 3> kRtc = {0x03, 0x04, 0x33};               // ref:693-697
    const auto has = [cmd](const auto& set) { return std::find(set.begin(), set.end(), cmd) != set.end(); };
    if (dest == 0x10 || dest == 0x11) return has(kMotor);
    if (dest == 0xB0) return has(kGps);
    if (dest == 0xB2) return has(kRtc);
    return false;
}

// SynScan 'P': only Get Device Version on the RA/Az (0x10) or Dec/Alt (0x11) board (doc:375-378). Every other
// documented 'P' slews, gotos or sets a position (doc:195-258, 436-445).
inline bool synscan_passthrough_read(std::string_view command) {
    static const std::string kRaVersion("P\x01\x10\xFE\x00\x00\x00\x02", 8);
    static const std::string kDecVersion("P\x01\x11\xFE\x00\x00\x00\x02", 8);
    return command == kRaVersion || command == kDecVersion;
}

inline std::optional<std::string> handset_read(RawCommandProtocol protocol, std::string_view command) {
    if (command.empty()) return std::nullopt;
    const char first = command.front();
    if (command.size() == 1 && kHandsetSingleByteReads.find(first) != std::string_view::npos) {
        return std::string(command);
    }
    if (first == 'K' && command.size() == 2) return std::string(command);
    if (first != 'P' || command.size() != 8) return std::nullopt;
    if (protocol == RawCommandProtocol::SynScan) {
        return synscan_passthrough_read(command) ? std::optional<std::string>(command) : std::nullopt;
    }
    const auto byte = [command](std::size_t i) { return static_cast<unsigned char>(command[i]); };
    const bool zero_data = byte(4) == 0 && byte(5) == 0 && byte(6) == 0;
    if (byte(1) != 0x01 || !zero_data || byte(7) < 1 || byte(7) > 4) return std::nullopt;
    return nexstar_passthrough_read(byte(2), byte(3)) ? std::optional<std::string>(command) : std::nullopt;
}

inline std::optional<std::string> skywatcher_read(std::string_view command) {
    if (!command.empty() && command.front() == ':') command.remove_prefix(1);
    if (!command.empty() && command.back() == '\r') command.remove_suffix(1);
    if (command.size() < 2 || !is_plain_ascii(command)) return std::nullopt;
    if (command[1] != '1' && command[1] != '2') return std::nullopt;
    const std::string_view data = command.substr(2);
    const char letter = command.front();
    const bool inquiry = kSkyWatcherInquiries.find(letter) != std::string_view::npos && data.empty();
    const bool extended = letter == 'q' && in(kSkyWatcherExtendedInquiries, data);
    if (!inquiry && !extended) return std::nullopt;
    return ":" + std::string(command);  // the driver adds the CR
}

}  // namespace raw_command_detail

/// The command to send when @p command is a read on @p protocol's allow-list, normalized to its whole frame (the
/// LX200 protocols get their ':' and '#', Sky-Watcher its ':'); nullopt when it is anything else. Pure: no I/O.
inline std::optional<std::string> allowed_raw_read(RawCommandProtocol protocol, std::string_view command) {
    using namespace raw_command_detail;
    switch (protocol) {
        case RawCommandProtocol::Ioptron: {
            // The wrapper adds a missing '#' but never a ':', so the ':' is required here.
            if (command.empty() || command.front() != ':') return std::nullopt;
            const auto body = lx200_body(command);
            if (!body || !in(kIoptronReads, *body)) return std::nullopt;
            return ":" + std::string(*body) + "#";
        }
        case RawCommandProtocol::ZwoAm: {
            const auto body = lx200_body(command);
            if (!body || !in(kZwoAmReads, *body)) return std::nullopt;
            return ":" + std::string(*body) + "#";
        }
        case RawCommandProtocol::OnStep: {
            const auto body = lx200_body(command);
            if (!body || body->size() + 2 > kOnStepMaxCommand || body->find(';') != std::string_view::npos) {
                return std::nullopt;
            }
            if (!in(kOnStepGets, *body) && !in(kOnStepOtherReads, *body)) return std::nullopt;
            return ":" + std::string(*body) + "#";
        }
        case RawCommandProtocol::SkyWatcherDirect:
            return skywatcher_read(command);
        case RawCommandProtocol::NexStar:
        case RawCommandProtocol::SynScan:
            return handset_read(protocol, command);
    }
    return std::nullopt;
}

/// @p command with every byte outside printable ASCII written as \xHH, for a log line or an error text. The result
/// is a by-value parameter its callers leave at its default: a local returned by NRVO leaves its exception cleanup
/// alone on the closing brace, which gcov counts as a line no test runs (#2896).
inline std::string escape_raw_command(std::string_view command, std::string out = {}) {
    out.reserve(out.size() + command.size());
    for (const char c : command) {
        const auto u = static_cast<unsigned char>(c);
        if (u >= 0x20 && u < 0x7F && c != '\\') {
            out.push_back(c);
        } else {
            char hex[5];
            std::snprintf(hex, sizeof hex, "\\x%02X", u);
            out += hex;
        }
    }
    return out;
}

/// The InvalidOperation text for a refused raw command (#2818).
inline std::string raw_command_refusal_text(std::string_view member, std::string_view command) {
    return std::string(member) + " refused: '" + escape_raw_command(command) +
           "' moves the mount or changes its limits, site or time; enable 'Allow raw motion commands' for this "
           "device in the web UI to send it";
}

/// The policy check a forwarding driver runs in each Command* member, after its connection check and before any I/O
/// (#2818). Returns the string to send: the normalized read, or, with @p allow_raw_motion on, @p command unchanged.
/// Anything else logs one INFO line and throws InvalidOperation: a refusal is a failure any LAN client can trigger,
/// so it is never logged at WARNING or above (decision 0007 rule 9). @p raw does not change the answer.
inline std::string checked_raw_command(RawCommandProtocol protocol, std::string_view member, std::string_view command,
                                       bool allow_raw_motion) {
    if (auto read = allowed_raw_read(protocol, command)) return std::move(*read);
    if (allow_raw_motion) return std::string(command);
    const std::string text = raw_command_refusal_text(member, command);
    ALPACA_LOG_INFO("telescope", text);
    throw AlpacaException(text, AlpacaError::InvalidOperation);
}

}  // namespace alpacacore::util
