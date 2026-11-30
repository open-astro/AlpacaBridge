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

// util::raw_command_policy (#2818): the per-protocol read-only allow-lists for Command* pass-through.

#include <alpacacore/util/logging.h>
#include <alpacacore/util/raw_command_policy.h>

#include <catch2/catch_test_macros.hpp>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace AlpacaError = alpacacore::AlpacaError;
using alpacacore::AlpacaException;
using alpacacore::util::allowed_raw_read;
using alpacacore::util::checked_raw_command;
using alpacacore::util::escape_raw_command;
using alpacacore::util::RawCommandProtocol;

namespace {

bool refused(RawCommandProtocol p, const std::string& command) { return !allowed_raw_read(p, command).has_value(); }

std::string bytes(std::initializer_list<int> list) {
    std::string out;
    for (const int b : list) out.push_back(static_cast<char>(b));
    return out;
}

}  // namespace

TEST_CASE("Raw command policy: iOptron passes exact reads and refuses motion, limits and two commands in one",
          "[goto-safety][raw-command-policy]") {
    const auto p = RawCommandProtocol::Ioptron;
    CHECK(allowed_raw_read(p, ":GLS#") == ":GLS#");
    CHECK(allowed_raw_read(p, ":GEP") == ":GEP#");  // the wrapper adds a missing '#'; the check does the same
    CHECK(allowed_raw_read(p, ":MountInfo#") == ":MountInfo#");
    CHECK(allowed_raw_read(p, ":FW1#") == ":FW1#");
    CHECK(refused(p, ":MS2#"));       // slew to the counterweight-up position
    CHECK(refused(p, ":SAL-89#"));    // altitude limit
    CHECK(refused(p, ":mw#"));        // continuous RA move
    CHECK(refused(p, ":GLS#:MS2#"));  // a read prefix must not carry a second command
    CHECK(refused(p, ":gls#"));       // the command language is case-sensitive
    CHECK(refused(p, " :GLS#"));      // no whitespace in the language
    CHECK(refused(p, "GLS#"));        // the wrapper never adds the ':'
    CHECK(refused(p, ":FW3#"));       // not in the document
    CHECK(refused(p, ""));
}

TEST_CASE("Raw command policy: ZWO AM passes exact reads case-sensitively and refuses the rest",
          "[goto-safety][raw-command-policy]") {
    const auto p = RawCommandProtocol::ZwoAm;
    CHECK(allowed_raw_read(p, ":GVP#") == ":GVP#");
    CHECK(allowed_raw_read(p, ":GVP") == ":GVP#");  // tests and clients send it with no '#'
    CHECK(allowed_raw_read(p, "GU") == ":GU#");
    CHECK(allowed_raw_read(p, ":Gh#") == ":Gh#");  // homed
    CHECK(allowed_raw_read(p, ":GH#") == ":GH#");  // DST: a different command
    CHECK(refused(p, ":gh#"));
    CHECK(refused(p, ":MS#"));
    CHECK(refused(p, ":SLL20#"));
    CHECK(refused(p, ":SMTI11/28/26&16:51:19&+00:00#"));
    CHECK(refused(p, ":GR#:MS#"));
    CHECK(refused(p, ":Q#"));
}

TEST_CASE("Raw command policy: OnStep passes gets and the exact reads, never a star-index get or a focuser command",
          "[goto-safety][raw-command-policy]") {
    const auto p = RawCommandProtocol::OnStep;
    CHECK(allowed_raw_read(p, ":GU#") == ":GU#");
    CHECK(allowed_raw_read(p, "GR") == ":GR#");
    CHECK(allowed_raw_read(p, ":GXE9#") == ":GXE9#");
    CHECK(allowed_raw_read(p, ":h?#") == ":h?#");
    CHECK(refused(p, ":GX09#"));  // resets the uploaded-star index
    CHECK(refused(p, ":GX0E#"));  // advances the uploaded-star index
    CHECK(refused(p, ":MS#"));
    CHECK(refused(p, ":Sh-10#"));
    CHECK(refused(p, ":F1s5000#"));
    CHECK(refused(p, ":FA#"));  // focuser reads share their prefix with writes; all refused through the telescope
    CHECK(refused(p, ":GR#:MS#"));
    CHECK(refused(p, ";GR#"));  // a checksummed frame
    CHECK(refused(p, ":LR#"));  // advances the library record
    CHECK(refused(p, ":G" + std::string(80, 'X') + "#"));
}

TEST_CASE("Raw command policy: OnStep refuses an unlisted :G get", "[goto-safety][raw-command-policy]") {
    const auto p = RawCommandProtocol::OnStep;
    CHECK(refused(p, ":GXZZ#"));  // in neither firmware
    CHECK(refused(p, ":GQ#"));    // in neither firmware
    CHECK(refused(p, ":GXFA#"));  // OnStep 4.x resets its worst-loop-time counter
}

TEST_CASE("Raw command policy: OnStep passes every listed get of both firmwares", "[goto-safety][raw-command-policy]") {
    const auto p = RawCommandProtocol::OnStep;
    for (const std::string_view get : alpacacore::util::raw_command_detail::kOnStepGets) {
        const std::string framed = ":" + std::string(get) + "#";
        CAPTURE(framed);
        CHECK(allowed_raw_read(p, framed) == framed);
        CHECK(allowed_raw_read(p, get) == framed);
    }
    CHECK(allowed_raw_read(p, ":GXA1#") == ":GXA1#");      // 4.x axis settings
    CHECK(allowed_raw_read(p, ":GXA1,M#") == ":GXA1,M#");  // OnStepX motor name
    CHECK(allowed_raw_read(p, ":GRa#") == ":GRa#");        // the driver's own RA read
    CHECK(refused(p, ":GXA1,1#"));                         // an axis parameter: p is unbounded, not listed
}

TEST_CASE("Raw command policy: Sky-Watcher direct passes no-data inquiries and the two extended inquiries",
          "[goto-safety][raw-command-policy]") {
    const auto p = RawCommandProtocol::SkyWatcherDirect;
    CHECK(allowed_raw_read(p, ":e1") == ":e1");
    CHECK(allowed_raw_read(p, "e1") == ":e1");     // the driver adds the CR; the ':' is supplied here
    CHECK(allowed_raw_read(p, ":j2\r") == ":j2");  // a CR the client added is not sent twice
    CHECK(allowed_raw_read(p, ":q1010000") == ":q1010000");
    CHECK(allowed_raw_read(p, ":s1") == ":s1");
    CHECK(refused(p, ":J1"));        // start motion
    CHECK(refused(p, ":G200"));      // motion mode
    CHECK(refused(p, ":E1000080"));  // set position
    CHECK(refused(p, ":W1080000"));  // extended setting
    CHECK(refused(p, ":q1000001"));  // an extended inquiry the driver does not use
    CHECK(refused(p, ":j1:J1"));     // a second ':' restarts the frame and would run :J1
    CHECK(refused(p, ":e3"));        // only channels 1 and 2
    CHECK(refused(p, ":e1FF"));      // an inquiry takes no data
    CHECK(refused(p, ":D1"));        // listed both as Set Sleep and as an inquiry
}

TEST_CASE("Raw command policy: NexStar passes single-byte reads and read-only pass-throughs by exact length",
          "[goto-safety][raw-command-policy]") {
    const auto p = RawCommandProtocol::NexStar;
    CHECK(allowed_raw_read(p, "e") == "e");
    CHECK(allowed_raw_read(p, "V") == "V");
    CHECK(allowed_raw_read(p, "Kx") == "Kx");
    const std::string get_position = bytes({'P', 0x01, 0x10, 0x01, 0x00, 0x00, 0x00, 0x03});
    CHECK(allowed_raw_read(p, get_position) == get_position);
    const std::string gps_version = bytes({'P', 0x01, 0xB0, 0xFE, 0x00, 0x00, 0x00, 0x02});
    CHECK(allowed_raw_read(p, gps_version) == gps_version);
    CHECK(refused(p, "r12AB0500,20000500"));                                          // GOTO
    CHECK(refused(p, bytes({'W', 0x21, 0x32, 0x29, 0x00, 0x76, 0x14, 0x11, 0x01})));  // set location
    CHECK(refused(p, bytes({'P', 0x02, 0x10, 0x24, 0x09, 0x00, 0x00, 0x00})));        // MC_MOVE_POS
    CHECK(refused(p, bytes({'P', 0x01, 0x10, 0x0B, 0x00, 0x00, 0x00, 0x00})));        // level start: zero data, moves
    CHECK(refused(p, bytes({'P', 0x01, 0x10, 0x19, 0x00, 0x00, 0x00, 0x00})));        // seek index: zero data, moves
    CHECK(refused(p, bytes({'P', 0x01, 0x10, 0x01, 0x05, 0x00, 0x00, 0x03})));        // a read command carrying data
    CHECK(refused(p, "VR1234,5678"));  // a read byte must not carry a second command
    CHECK(refused(p, "M"));            // cancel GOTO changes motion behind the driver
}

TEST_CASE("Raw command policy: SynScan passes single-byte reads and only the two version pass-throughs",
          "[goto-safety][raw-command-policy]") {
    const auto p = RawCommandProtocol::SynScan;
    CHECK(allowed_raw_read(p, "L") == "L");
    CHECK(allowed_raw_read(p, "t") == "t");
    const std::string ra_version = bytes({'P', 0x01, 0x10, 0xFE, 0x00, 0x00, 0x00, 0x02});
    CHECK(allowed_raw_read(p, ra_version) == ra_version);
    CHECK(refused(p, bytes({'P', 0x01, 0x10, 0x01, 0x00, 0x00, 0x00, 0x03})));        // a NexStar read, not in SynScan
    CHECK(refused(p, bytes({'P', 0x02, 0x10, 0x24, 0x09, 0x00, 0x00, 0x00})));        // fixed-rate slew
    CHECK(refused(p, bytes({'H', 0x0F, 0x1A, 0x00, 0x04, 0x06, 0x05, 0xFB, 0x01})));  // set time
    CHECK(refused(p, "eM"));
}

TEST_CASE("Raw command policy: a refused command is InvalidOperation naming the member and the setting",
          "[goto-safety][raw-command-policy]") {
    try {
        (void)checked_raw_command(RawCommandProtocol::Ioptron, alpacacore::util::kCommandBlindMember, ":MS2#", false);
        FAIL("expected InvalidOperation");
    } catch (const AlpacaException& e) {
        CHECK(e.error_code() == AlpacaError::InvalidOperation);
        CHECK(std::string(e.what()) ==
              "CommandBlind refused: ':MS2#' moves the mount or changes its limits, site or time; enable 'Allow raw "
              "motion commands' for this device in the web UI to send it");
    }
}

TEST_CASE("Raw command policy: a refusal is logged once at INFO, never at WARNING (decision 0007 rule 9)",
          "[goto-safety][raw-command-policy]") {
    namespace logging = alpacacore::logging;
    std::vector<std::pair<logging::LogLevel, std::string>> lines;
    const logging::LogSink previous = logging::get_log_sink();
    const logging::LogLevel previous_level = logging::get_log_level();
    logging::set_log_level(logging::LogLevel::Trace);  // INFO must reach the sink whatever the global level
    logging::set_log_sink([&lines](logging::LogLevel level, std::string_view, std::string_view message) {
        lines.emplace_back(level, std::string(message));
    });
    try {
        (void)checked_raw_command(RawCommandProtocol::ZwoAm, alpacacore::util::kCommandBlindMember, ":MS#", false);
    } catch (const AlpacaException&) {  // NOLINT(bugprone-empty-catch): the refusal is the case's premise
    }
    logging::set_log_sink(previous);
    logging::set_log_level(previous_level);
    REQUIRE(lines.size() == 1);
    CHECK(lines.front().first == logging::LogLevel::Info);
    CHECK(lines.front().second.find("CommandBlind refused: ':MS#'") != std::string::npos);
}

TEST_CASE("Raw command policy: the override sends the client's string unchanged, and a read is normalized",
          "[goto-safety][raw-command-policy]") {
    CHECK(checked_raw_command(RawCommandProtocol::Ioptron, alpacacore::util::kCommandStringMember, ":MS2#", true) ==
          ":MS2#");
    CHECK(checked_raw_command(RawCommandProtocol::ZwoAm, alpacacore::util::kCommandStringMember, "GVP", false) ==
          ":GVP#");
}

TEST_CASE("Raw command policy: a binary command is escaped in the refusal text", "[raw-command-policy]") {
    CHECK(escape_raw_command(bytes({'W', 0x21, 0x00, 0xFE})) == "W!\\x00\\xFE");
    CHECK(escape_raw_command("a\\b") == "a\\x5Cb");
}

// open-astro#2896
TEST_CASE("Raw command policy: a NexStar pass-through read is checked against its own device's list",
          "[raw-command-policy]") {
    using alpacacore::util::raw_command_detail::nexstar_passthrough_read;
    CHECK(nexstar_passthrough_read(0xB0, 0x01));        // GPS: is linked
    CHECK_FALSE(nexstar_passthrough_read(0xB0, 0x3B));  // a motor read is not a GPS read
    CHECK(nexstar_passthrough_read(0xB2, 0x03));        // RTC: get date
    CHECK_FALSE(nexstar_passthrough_read(0xB2, 0x01));  // a GPS read is not an RTC read
    CHECK_FALSE(nexstar_passthrough_read(0x20, 0x01));  // a device with no list passes only GET_VER
    CHECK(nexstar_passthrough_read(0x20, 0xFE));
}

TEST_CASE("Raw command policy: a protocol outside the enum passes nothing", "[raw-command-policy]") {
    CHECK_FALSE(allowed_raw_read(static_cast<RawCommandProtocol>(99), ":GR#").has_value());
}
