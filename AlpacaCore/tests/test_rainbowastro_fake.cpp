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

// FakeRainbowAstroMount (fake_rainbowastro_mount.h): the framing the Rainbow Astro driver tests rely on. The cases
// drive respond() on a FakeTaskClock, and the last one drives both transports through a raw fd, so they pin the fake,
// not the driver.

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "catch2_compat.h"
#include "fake_rainbowastro_mount.h"
#include "fake_task_clock.h"

namespace {

using alpacacore::test::FakeRainbowAstroMount;
using alpacacore::test::FakeRainbowAstroOptions;
using alpacacore::test::FakeTaskClock;
using Axis = FakeRainbowAstroMount::Axis;
using namespace std::chrono_literals;

constexpr double kSidereal = FakeRainbowAstroMount::kVendorSiderealDegPerSec;

// A mount on a fake clock whose acks go out with the reply bytes, so respond() shows them.
struct Rig {
    FakeTaskClock clock;
    FakeRainbowAstroMount mount;
    explicit Rig(FakeRainbowAstroOptions options = {}) : mount(clock, options) { mount.set_ack_latency(0ms); }
    std::string ask(const std::string& bytes) { return mount.respond(bytes); }
};

// 'd' a digit, 's' a sign, anything else itself.
bool has_shape(const std::string& text, const std::string& shape) {
    if (text.size() != shape.size()) return false;
    for (std::size_t i = 0; i < text.size(); ++i) {
        const char c = text[i];
        if (shape[i] == 'd' && (c < '0' || c > '9')) return false;
        if (shape[i] == 's' && c != '+' && c != '-') return false;
        if (shape[i] != 'd' && shape[i] != 's' && c != shape[i]) return false;
    }
    return true;
}

std::string hms_tenths(double hours) {
    const long long tenths = std::llround(std::fmod(hours + 24.0, 24.0) * 36000.0) % 864000LL;
    char buf[24];
    std::snprintf(buf, sizeof(buf), "%02lld:%02lld:%02lld.%lld", tenths / 36000, (tenths / 600) % 60,
                  (tenths / 10) % 60, tenths % 10);
    return buf;
}

// The :Sr/:Sd pair (acks read back, inline) and :MS# of a GoTo to the meridian at @p dec.
void goto_meridian(Rig& rig, double dec_degrees) {
    const double ra = rig.mount.motion().lst_hours();
    REQUIRE(rig.ask(":Sr" + hms_tenths(ra) + "#") == "1");
    char dec[32];
    std::snprintf(dec, sizeof(dec), ":Sd%c%02d*00:00.0#", dec_degrees < 0 ? '-' : '+',
                  static_cast<int>(std::fabs(dec_degrees)));
    REQUIRE(rig.ask(dec) == "1");
    REQUIRE(rig.ask(":MS#").empty());
}

// The host end of either transport: a TCP socket or the pty slave, read with a deadline.
class HostLink {
public:
    explicit HostLink(const FakeRainbowAstroMount& mount) {
        if (mount.transport() == FakeRainbowAstroOptions::Transport::Serial) {
            fd_ = ::open(mount.slave_path().c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        } else {
            fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
            sockaddr_in addr{};
            addr.sin_family = AF_INET;
            addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
            addr.sin_port = htons(static_cast<std::uint16_t>(mount.port()));
            if (::connect(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
                ::close(fd_);
                fd_ = -1;
            }
        }
    }
    ~HostLink() {
        if (fd_ >= 0) ::close(fd_);
    }
    HostLink(const HostLink&) = delete;
    HostLink& operator=(const HostLink&) = delete;

    bool ok() const { return fd_ >= 0; }
    bool send(const std::string& bytes) const {
        return ::write(fd_, bytes.data(), bytes.size()) == static_cast<ssize_t>(bytes.size());
    }
    /// Bytes until @p n have arrived or @p bound passes.
    std::string read_n(std::size_t n, std::chrono::milliseconds bound = 2000ms) {
        std::string out;
        const auto deadline = std::chrono::steady_clock::now() + bound;
        while (out.size() < n && !closed_) {
            const auto left =
                std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now());
            if (left.count() <= 0) break;
            struct pollfd pfd {};
            pfd.fd = fd_;
            pfd.events = POLLIN;
            if (::poll(&pfd, 1, static_cast<int>(left.count())) <= 0) continue;
            char c = 0;
            const ssize_t got = ::read(fd_, &c, 1);
            if (got == 1) {
                out += c;
            } else if (got == 0 || (errno != EAGAIN && errno != EINTR)) {
                closed_ = true;  // EOF, ECONNRESET, or EIO from a severed pty
            }
        }
        return out;
    }
    /// Bytes up to and including the next '#', or what arrived before @p bound.
    std::string read_frame(std::chrono::milliseconds bound = 2000ms) {
        std::string out;
        while (out.empty() || out.back() != '#') {
            const std::string c = read_n(1, bound);
            if (c.empty()) break;
            out += c;
        }
        return out;
    }
    bool closed() const { return closed_; }

private:
    int fd_ = -1;
    bool closed_ = false;
};

}  // namespace

// Falsified by: fake_rainbowastro_mount.h answer_locked() reporting the :GG# offset uninverted, :Gg# longitude East
// positive, a :GR# payload without its colons, or :GH#/:CT# on an MC model after set_rst_series(false).
TEST_CASE("FakeRainbowAstroMount - replies carry the echoed prefix in the hardware shapes",
          "[rainbowastro][telescope][unit]") {
    Rig rig;
    CHECK(rig.ask(":AV#") == ":AV260319#");
    CHECK(has_shape(rig.ask(":GR#"), ":GRdd:dd:dd.d#"));  // colons inside the payload [H]
    CHECK(has_shape(rig.ask(":GD#"), ":GDsdd*dd'dd.d#"));
    CHECK(has_shape(rig.ask(":GA#"), ":GAsdd*dd'dd.d#"));
    CHECK(has_shape(rig.ask(":GZ#"), ":GZddd*dd'dd.d#"));
    // Virtual time 0 is 2026-01-01T00:00:00Z; the mount keeps UTC+10 and reports the offset inverted.
    CHECK(rig.ask(":GL#") == ":GL10:00:00#");
    CHECK(rig.ask(":GC#") == ":GC01/01/26#");
    CHECK(rig.ask(":GG#") == ":GG-10#");
    CHECK(rig.ask(":Gt#") == ":Gt-33*51'24#");
    CHECK(rig.ask(":Gg#") == ":Gg-151*12'55#");  // West positive: 151.2 east reads negative
    CHECK(rig.ask(":CU0#") == ":CU0=0.8#");
    CHECK(rig.ask(":CU1#") == ":CU1=0020#");
    CHECK(rig.ask(":CU2#") == ":CU2=0100#");
    CHECK(rig.ask(":CU3#") == ":CU3=1500#");
    CHECK(rig.ask(":CG3#") == ":CG3+000.0000#");
    CHECK(has_shape(rig.ask(":CY#"), ":CYsddd.dd/sddd.dd#"));
    CHECK(rig.ask(":AT#") == ":AT0#");
    CHECK(rig.ask(":Ct?#") == ":CT0#");
    CHECK(rig.ask(":CT#") == ":CT21.5|19.0|18.5#");  // a board temperature starting '2' is the CT collision bait
    CHECK(rig.ask(":CL#") == ":CL0#");
    CHECK(rig.ask(":AH#") == ":AH0#");
    CHECK(rig.ask(":GH#") == ":GH0#");
    CHECK(rig.ask(":XY#").empty());  // an unknown command gets no reply
    CHECK(rig.ask(":Q#").empty());   // blind
    rig.mount.set_rst_series(false);
    CHECK(rig.ask(":GH#").empty());
    CHECK(rig.ask(":CT#").empty());
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: fake_rainbowastro_mount.h ack_locked() keeping a one-shot Glued, Missing or Zero ack mode past its
// count, or parse_target_dms()/parse_hms_tenths() taking the vendor's "'" separator, 60 seconds or an unsigned Dec.
TEST_CASE("FakeRainbowAstroMount - the :Sr/:Sd ack is a bare 1, loose, glued, missing or a lone 0",
          "[rainbowastro][telescope][unit]") {
    Rig rig;
    CHECK(rig.ask(":Sr05:30:00.0#") == "1");
    CHECK(rig.ask(":Sd-20*15:00.0#") == "1");
    CHECK(rig.mount.target_equatorial().first == Catch::Approx(5.5));
    CHECK(rig.mount.target_equatorial().second == Catch::Approx(-20.25));

    rig.mount.set_ack_mode(FakeRainbowAstroMount::AckMode::Glued, 1);
    CHECK(rig.ask(":Sr06:00:00.0#").empty());
    const std::string glued = rig.ask(":GR#");
    CHECK(glued.rfind("1:GR", 0) == 0);        // the ack in front of the next frame
    CHECK(rig.ask(":Sd+10*00:00.0#") == "1");  // one shot: loose again

    rig.mount.set_ack_mode(FakeRainbowAstroMount::AckMode::Missing, 1);
    CHECK(rig.ask(":Sr06:00:00.0#").empty());
    rig.mount.set_ack_mode(FakeRainbowAstroMount::AckMode::Zero, 1);
    CHECK(rig.ask(":Sr06:00:00.0#") == "0");
    CHECK(rig.mount.protocol_violations().empty());

    // The vendor's "'" seconds separator, 60 seconds, and a missing sign are not the hardware form: no ack, recorded.
    CHECK(rig.ask(":Sd-20*15'00.0#").empty());
    CHECK(rig.ask(":Sr05:30:60.0#").empty());
    CHECK(rig.ask(":Sd20*15:00.0#").empty());
    CHECK(rig.mount.protocol_violations().size() == 3);
}

// Falsified by: fake_rainbowastro_mount.h update_motion_locked() queueing :MM0# when the GoTo starts instead of when
// the model stops, or handle_locked() ignoring set_event_placement().
TEST_CASE("FakeRainbowAstroMount - a GoTo ends with MM0 in front of the next reply, never at once",
          "[rainbowastro][telescope][unit]") {
    Rig rig;
    goto_meridian(rig, -60.0);  // 30 degrees from the pole at 6.25 degrees/s
    CHECK(rig.ask(":CL#") == ":CL1#");
    CHECK(has_shape(rig.ask(":GD#"), ":GDsdd*dd'dd.d#"));  // no MM yet
    rig.clock.advance(10s);
    const std::string landed = rig.ask(":GR#");
    CHECK(landed.rfind(":MM0#:GR", 0) == 0);
    CHECK(rig.ask(":CL#") == ":CL0#");
    CHECK(rig.ask(":GD#") == ":GD-60*00'00.0#");

    rig.mount.set_event_placement(FakeRainbowAstroMount::EventPlacement::AfterReply);
    goto_meridian(rig, -50.0);
    rig.clock.advance(10s);
    const std::string after = rig.ask(":GD#");
    CHECK(after == ":GD-50*00'00.0#:MM0#");

    rig.mount.set_event_placement(FakeRainbowAstroMount::EventPlacement::InPlaceOfReply);
    goto_meridian(rig, -40.0);
    rig.clock.advance(10s);
    CHECK(rig.ask(":AT#") == ":MM0#");  // the reply follows in a later write on the transport

    rig.mount.set_event_placement(FakeRainbowAstroMount::EventPlacement::BeforeReply);
    rig.mount.inject(":CM00#");
    CHECK(rig.ask(":AT#") == ":CM00#:AT0#");
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: fake_rainbowastro_mount.h start_goto_locked() starting a GoTo below the lower limit instead of
// answering :MML#, stop_all_locked() not answering :MME# for a running GoTo, or a zero-length GoTo answering under
// set_zero_length_goto_silent(true).
TEST_CASE("FakeRainbowAstroMount - a refused target sends MML at once and a stopped GoTo sends MME",
          "[rainbowastro][telescope][unit]") {
    Rig rig;
    CHECK(rig.ask(":Sr00:00:00.0#") == "1");
    CHECK(rig.ask(":Sd+60*00:00.0#") == "1");  // below the horizon from 33.9 south, whatever the hour angle
    CHECK(rig.ask(":MS#") == ":MML#");
    CHECK(rig.ask(":CL#") == ":CL0#");

    goto_meridian(rig, -60.0);
    CHECK(rig.ask(":Q#") == ":MME#");
    CHECK(rig.ask(":CL#") == ":CL0#");
    rig.clock.advance(10s);
    CHECK(rig.ask(":AT#") == ":AT0#");  // no MM0 for the cancelled GoTo

    // A GoTo to where the mount already is: wire-exact so the travel is zero.
    rig.mount.set_zero_length_goto_silent(true);
    rig.mount.set_position(5.5, -60.0);
    CHECK(rig.ask(":Sr05:30:00.0#") == "1");
    CHECK(rig.ask(":Sd-60*00:00.0#") == "1");
    CHECK(rig.ask(":MS#").empty());
    CHECK(rig.ask(":CL#") == ":CL0#");
    CHECK(rig.ask(":AT#") == ":AT0#");
    CHECK(rig.mount.protocol_violations().empty());
}

// The RST-135's Dec motor sense by pier side (ConformU 2026-12-21, firmware 260319): the fake must move the sky
// Declination the way the mount did, or the driver tests could not see a driver that ignores the pier side.
// Falsified by: fake_rainbowastro_mount.h dec_sky_sense_locked() answering +1 on both sides (the old sky-referenced
// :Ms#), or the :CY# reply ignoring set_pier_side_override().
TEST_CASE("FakeRainbowAstroMount - :Ms# lowers Dec on pierEast and raises it on pierWest",
          "[rainbowastro][telescope][unit]") {
    // The :CY# Dec-axis angle less the CG3 offset (both in the reply, RST-protocol.md section 5).
    const auto axis_less_offset = [](Rig& rig) {
        const std::string cy = rig.ask(":CY#");
        const std::string cg3 = rig.ask(":CG3#");
        REQUIRE(cy.rfind(":CY", 0) == 0);
        REQUIRE(cg3.rfind(":CG3", 0) == 0);
        return std::stod(cy.substr(3, cy.find('/') - 3)) - std::stod(cg3.substr(4));
    };
    // Dec after a 10 s :Ms# jog at the centering speed (20x) from Dec 30 at hour angle @p ha, tracking on.
    const auto jog_north_wire = [](Rig& rig, double ha) {
        rig.mount.set_position(std::fmod(rig.mount.motion().lst_hours() - ha + 48.0, 24.0), 30.0);
        CHECK(rig.ask(":CtA#").empty());
        CHECK(rig.ask(":RC#").empty());
        CHECK(rig.ask(":Ms#").empty());
        rig.clock.advance(10s);
        CHECK(rig.ask(":Qs#").empty());
        return rig.mount.motion().dec_degrees() - 30.0;
    };
    SECTION("pierEast (hour angle +3): :Ms# lowers Dec") {
        Rig rig;
        rig.mount.set_dec_axis_offset(70.0);
        CHECK(jog_north_wire(rig, 3.0) < -0.5);
        CHECK(axis_less_offset(rig) < 90.0);
    }
    SECTION("pierWest (hour angle -3): :Ms# raises Dec") {
        Rig rig;
        rig.mount.set_dec_axis_offset(70.0);
        CHECK(jog_north_wire(rig, -3.0) > 0.5);
        CHECK(axis_less_offset(rig) > 90.0);
    }
    SECTION("tracked past the meridian on pierWest (hour angle +0.5, the side kept): :Ms# raises Dec") {
        Rig rig;
        rig.mount.set_dec_axis_offset(70.0);
        rig.mount.set_pier_side_override(1);
        CHECK(jog_north_wire(rig, 0.5) > 0.5);
        CHECK(axis_less_offset(rig) > 90.0);
    }
}

// Falsified by: fake_rainbowastro_mount.h retime_jogs_locked() not retiming a running jog on a rate select or a write
// to the selected preset, stop_direction_locked() stopping both directions of an axis, or answer_locked() taking an
// out-of-range preset write.
TEST_CASE("FakeRainbowAstroMount - one rate select drives both axes and per-axis stops stop one direction",
          "[rainbowastro][telescope][unit]") {
    Rig rig;
    CHECK(rig.mount.selected_rate_slot() == 3);  // Max until selected
    CHECK(rig.ask(":RC#").empty());
    CHECK(rig.ask(":Me#").empty());
    CHECK(rig.ask(":Mn#").empty());
    CHECK(rig.mount.jog_rate_deg_per_s(Axis::Ra) == Catch::Approx(20.0 * kSidereal));
    CHECK(rig.mount.jog_rate_deg_per_s(Axis::Dec) == Catch::Approx(-20.0 * kSidereal));

    // A select for one axis retimes the jog already running on the other (design G1).
    CHECK(rig.ask(":RS#").empty());
    CHECK(rig.mount.jog_rate_deg_per_s(Axis::Ra) == Catch::Approx(1500.0 * kSidereal));
    CHECK(rig.ask(":Cu3=0100#").empty());  // a write to the selected preset retimes too, and is recorded
    CHECK(rig.mount.jog_rate_deg_per_s(Axis::Dec) == Catch::Approx(-100.0 * kSidereal));
    REQUIRE(rig.mount.preset_writes().size() == 1);
    CHECK(rig.mount.preset_writes()[0].slot == 3);
    CHECK(rig.mount.preset_writes()[0].text == "0100");
    CHECK(rig.ask(":CU3#") == ":CU3=0100#");
    CHECK(rig.ask(":Cu0=0.5#").empty());
    CHECK(rig.ask(":CU0#") == ":CU0=0.5#");

    CHECK(rig.ask(":Qw#").empty());  // RA- stop: the RA+ jog runs on
    CHECK(rig.mount.jog_direction(Axis::Ra) == 1);
    CHECK(rig.ask(":Qe#").empty());
    CHECK(rig.mount.jog_direction(Axis::Ra) == 0);
    CHECK(rig.ask(":Qs#").empty());  // Dec+ stop: the Dec- jog runs on
    CHECK(rig.mount.jog_direction(Axis::Dec) == -1);
    CHECK(rig.ask(":Qn#").empty());
    CHECK(rig.mount.jog_direction(Axis::Dec) == 0);

    CHECK(rig.ask(":CtA#").empty());
    CHECK(rig.ask(":AT#") == ":AT1#");
    rig.mount.set_axis_stop_drops_tracking(true);
    CHECK(rig.ask(":Qe#").empty());
    CHECK(rig.ask(":AT#") == ":AT0#");

    // Out-of-range and malformed preset writes are not taken.
    CHECK(rig.ask(":Cu0=1.5#").empty());
    CHECK(rig.ask(":Cu1=20#").empty());
    CHECK(rig.mount.preset_writes().size() == 2);
    CHECK(rig.mount.protocol_violations().size() == 2);
}

// Falsified by: fake_rainbowastro_mount.h respond_with() not recording a command written while an :Sr/:Sd ack was
// unread, recording one behind an ack the delay rule withheld, or answer_locked() not recording :SPH#/:CtU#.
TEST_CASE("FakeRainbowAstroMount - a command written before the ack could be read is a protocol violation",
          "[rainbowastro][telescope][unit]") {
    Rig rig;
    // :Sd in the same read as :Sr: the host wrote it before the :Sr ack went out.
    CHECK(rig.ask(":Sr05:30:00.0#:Sd-20*15:00.0#") == "11");
    REQUIRE(rig.mount.protocol_violations().size() == 1);
    CHECK(rig.mount.protocol_violations()[0].rfind(":Sd-20*15:00.0#", 0) == 0);

    rig.mount.set_drop_command_with_unread_ack(true);
    CHECK(rig.ask(":Sr06:00:00.0#:Sd+10*00:00.0#") == "1");  // the :Sd is dropped
    CHECK(rig.mount.target_equatorial().second == Catch::Approx(-20.25));
    CHECK(rig.mount.protocol_violations().size() == 2);

    // An ack the knob holds back is not the host's violation.
    Rig late;
    late.mount.delay_reply(":Sr", std::chrono::hours(1), 1);
    CHECK(late.ask(":Sr05:30:00.0#").empty());
    CHECK(late.ask(":Sd-20*15:00.0#") == "1");
    CHECK(late.mount.protocol_violations().empty());

    // Commands the driver must never send are recorded too.
    CHECK(rig.ask(":SPH#").empty());
    CHECK(rig.ask(":CtU#").empty());
    CHECK(rig.mount.protocol_violations().size() == 4);
}

// Falsified by: fake_rainbowastro_mount.h gated_locked() answering :Qe#, :CU3# or :GG# below firmware 200625, or gating
// :CU0#.
TEST_CASE("FakeRainbowAstroMount - firmware below 200625 ignores and records the gated commands",
          "[rainbowastro][telescope][unit]") {
    Rig rig;
    rig.mount.set_firmware(200624);
    CHECK(rig.ask(":AV#") == ":AV200624#");
    CHECK(rig.ask(":Qe#").empty());
    CHECK(rig.ask(":CU3#").empty());
    CHECK(rig.ask(":GG#").empty());
    CHECK(rig.ask(":CU0#") == ":CU0=0.8#");  // the guide preset predates the gate
    REQUIRE(rig.mount.protocol_violations().size() == 3);
    CHECK(rig.mount.protocol_violations()[0].find("200624") != std::string::npos);
}

// Falsified by: fake_rainbowastro_mount.h answer_locked() answering :AV# before :AR# selects the Rainbow protocol, or
// taking :AU# heard over WiFi as the switch to the WiFi interface.
TEST_CASE("FakeRainbowAstroMount - a mount on LX200 or on the other interface answers nothing until switched",
          "[rainbowastro][telescope][unit]") {
    FakeRainbowAstroOptions lx200;
    lx200.rainbow_protocol = false;
    Rig a(lx200);
    CHECK(a.ask(":AV#").empty());
    CHECK(a.ask(":AR#").empty());
    CHECK(a.ask(":AV#") == ":AV260319#");

    FakeRainbowAstroOptions usb_active;  // a TCP fake whose handset has USB active
    usb_active.interface_active = false;
    Rig b(usb_active);
    CHECK(b.ask(":AV#").empty());
    CHECK(b.ask(":AU#").empty());  // the USB switch, heard over WiFi, leaves WiFi off
    CHECK(b.ask(":AV#").empty());
    CHECK(b.ask(":AW#").empty());
    CHECK(b.ask(":AV#") == ":AV260319#");
    CHECK(a.mount.protocol_violations().empty());
    CHECK(b.mount.protocol_violations().empty());
}

// Falsified by: fake_rainbowastro_mount.h respond_with() logging junk before a colon as a command, or dropping a
// command split across two reads instead of holding the first part.
TEST_CASE("FakeRainbowAstroMount - junk before a colon is dropped and a command split across reads pairs",
          "[rainbowastro][telescope][unit]") {
    Rig rig;
    CHECK(rig.ask(std::string("K\x05")).empty());  // the SynScan echo guard's bytes
    CHECK(rig.ask(":A").empty());
    CHECK(rig.ask("V#") == ":AV260319#");
    CHECK(rig.mount.junk() == std::string("K\x05"));
    CHECK(rig.ask(":CtM#").empty());
    CHECK(rig.ask(":Ct?#") == ":CT2#");  // CT2 is lunar on this mount
    rig.mount.set_tracking_echo(true);
    CHECK(rig.ask(":CtS#") == ":CTS#");
    CHECK(rig.ask(":Ct?#") == ":CT1#");
    CHECK(rig.mount.commands().size() == 5);
}

// Falsified by: fake_rainbowastro_mount.h answer_locked() storing the :SG offset uninverted, write_local_locked()
// writing the :SC/:SL local time as UTC, or the :Sg handler reading West as East in the motion model.
TEST_CASE("FakeRainbowAstroMount - clock writes use the inverted UTC offset", "[rainbowastro][telescope][unit]") {
    Rig rig;
    CHECK(rig.ask(":SG-09#").empty());  // GMT+9
    CHECK(rig.mount.utc_offset_east_hours() == 9);
    CHECK(rig.ask(":GG#") == ":GG-09#");
    CHECK(rig.ask(":SC12/31/26#").empty());
    CHECK(rig.ask(":SL23:30:00#").empty());
    CHECK(rig.ask(":GC#") == ":GC12/31/26#");
    CHECK(rig.ask(":GL#") == ":GL23:30:00#");
    CHECK(rig.ask(":St+45*30'00#").empty());
    CHECK(rig.ask(":Sg+075*00'00#").empty());  // 75 West
    CHECK(rig.ask(":Gt#") == ":Gt+45*30'00#");
    CHECK(rig.ask(":Gg#") == ":Gg+075*00'00#");
    CHECK(rig.mount.motion().site_longitude_degrees() == Catch::Approx(-75.0));
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: fake_rainbowastro_mount.h update_motion_locked() not queueing :CH<outcome># in front of the next reply
// when the home search ends, or answering :GH# with a stale outcome.
TEST_CASE("FakeRainbowAstroMount - a home search ends with CH in front of the next reply",
          "[rainbowastro][telescope][unit]") {
    Rig rig;
    rig.mount.set_position(rig.mount.motion().lst_hours(), -40.0);  // away from home (the pole)
    CHECK(rig.ask(":Ch#").empty());
    CHECK(rig.ask(":AH#") == ":AH1#");
    rig.clock.advance(20s);
    CHECK(rig.ask(":AH#") == ":CHO#:AH0#");
    CHECK(rig.ask(":GH#") == ":GHO#");

    rig.mount.set_home_outcome('<');
    rig.mount.set_position(rig.mount.motion().lst_hours(), -40.0);
    CHECK(rig.ask(":Ch#").empty());
    rig.clock.advance(20s);
    CHECK(rig.ask(":GH#") == ":CH<#:GH<#");
    CHECK(rig.mount.protocol_violations().empty());
}

// Falsified by: fake_rainbowastro_mount.h write_out() or run_serial() dropping an injected frame on one transport,
// ack_locked() sending a Glued ack before the next frame, sever_link() leaving the host's end open, or hold_reply()
// writing the reply before release_held(), or release_held() never writing it.
TEST_CASE("FakeRainbowAstroMount - frames reach the host over TCP and serial, unsolicited and glued ones included",
          "[rainbowastro][telescope][unit]") {
    for (const auto transport : {FakeRainbowAstroOptions::Transport::Tcp, FakeRainbowAstroOptions::Transport::Serial}) {
        FakeRainbowAstroOptions options;
        options.transport = transport;
        FakeTaskClock clock;
        FakeRainbowAstroMount mount(clock, options);  // default 2 ms ack latency: the ack goes out on its own
        REQUIRE(mount.ok());
        HostLink host(mount);
        REQUIRE(host.ok());

        REQUIRE(host.send(":AV#"));
        CHECK(host.read_frame() == ":AV260319#");
        REQUIRE(host.send(":Sr05:30:00.0#"));
        CHECK(host.read_n(1) == "1");
        mount.inject(":MME#", FakeRainbowAstroMount::When::Now);
        CHECK(host.read_frame() == ":MME#");

        mount.set_ack_mode(FakeRainbowAstroMount::AckMode::Glued, 1);
        REQUIRE(host.send(":Sd-20*15:00.0#"));
        CHECK(host.read_n(1, 100ms).empty());  // held
        mount.inject(":MM0#", FakeRainbowAstroMount::When::Now);
        CHECK(host.read_frame() == "1:MM0#");

        mount.delay_reply(":GR#", 50ms, 1);
        REQUIRE(host.send(":GR#"));
        CHECK(has_shape(host.read_frame(), ":GRdd:dd:dd.d#"));  // late, but it arrives

        mount.hold_reply(":GR#");
        REQUIRE(host.send(":GR#"));
        CHECK(host.read_n(1, 100ms).empty());  // held until the case lets it go
        mount.release_held();
        CHECK(has_shape(host.read_frame(), ":GRdd:dd:dd.d#"));
        CHECK(mount.protocol_violations().empty());

        mount.sever_link();
        (void)host.read_n(1, 2000ms);
        CHECK(host.closed());
    }
}
