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

// The Rainbow Astro RST/MC wire layer: one SerialLink (USB, FTDI, 115200 8N1) or one TCP socket (the mount's access
// point, 192.168.5.1:7100) per wrapper, a prefix-dispatching frame reader, the bare '1' ack of :Sr/:Sd, the event
// mailbox, the identity check and firmware gate, and the Auto serial scan. Protocol summary and evidence tags:
// AlpacaCore/external/RainbowAstro/RST-protocol.md. Every wire behaviour below is per the vendor driver and the
// protocol PDF and is unconfirmed on hardware unless a comment says otherwise (fake evidence only).
//
// Input is never flushed on the connected link: the mount sends :MMx#, :CHx# and :CM...# at any time, and a flush
// would eat them (an :MME# arrived where a :GA# reply was expected on a real RST-135). Replies are paired by prefix
// and shape; every other complete frame is routed to the mailbox or dropped at DEBUG. The auto-detect probe is the
// one place that flushes: it owns a freshly opened port with no session to lose (the probe_skywatcher_port pattern
// the maintainer decision names).

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_epoch.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/network_endpoint_claim.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/util/serial_read.h>
#include <alpacacore/util/serial_scan.h>
#include <alpacacore/util/synscan_handset_probe.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/tcp_connect.h>
#include <alpacacore/vendor/rainbowastro/rainbowastro_protocol_wrapper.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <iterator>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

namespace alpacacore::vendor::rainbowastro {

namespace {

using Clock = std::chrono::steady_clock;

// The log component of every line this vendor writes (one name, as the driver's AsyncConnectable tag), also the
// shared scan's Probing, Found and Counted lines (SerialScanSpec::log_tag).
constexpr const char* kLog = "RainbowAstro";

// Operator-facing owner of the serial-port registry claim: the probe and the connected link use the same one, so the
// auto-detect scan can tell a connected Rainbow Astro entry (a sibling) from another vendor's device (#1202).
constexpr const char* kSerialOwner = "Rainbow Astro mount";

// The read slice: the longest one read_until() call waits before the wrapper looks at its cancel flags again, and the
// late-byte grace after a deadline (the byte in flight settles a reply). 100 ms on serial; the socket's 200 ms on TCP.
constexpr int kSerialReadSliceMs = 100;
constexpr int kDefaultTcpReadSliceMs = 200;

// One deadline for the host lookup, the endpoint claim and the TCP connect.
constexpr int kTcpConnectTimeoutMs = 2000;

// The vendor driver's pacing between connect-time setup commands, kept only between the mode-recovery commands
// (:AU#/:AW#, :AR#) and the :AV# retry.
// TODO(rainbowastro-hw): whether any gap is needed (RST-protocol.md section 9 #5).
constexpr std::chrono::milliseconds kSetupGap{20};

// :AV# tries after the mode-recovery commands, and on an auto-resolved endpoint (the INDIGO driver's count).
constexpr int kIdentityTries = 3;

// How long the SynScan echo guard waits for a hand controller (util/synscan_handset_probe.h: a live handset answers
// in 16-135 ms), as probe_skywatcher_port does.
constexpr int kSynScanEchoTimeoutMs = 300;

// The most unsolicited frames the mailbox keeps between two take_events() calls; the oldest go first.
constexpr std::size_t kMailboxCap = 256;

// The tail of the bytes read during the identity check that a refusal quotes.
constexpr std::size_t kIdentityQuoteCap = 48;

constexpr const char* kCancelledText = "Rainbow Astro mount connection cancelled";
constexpr const char* kNotConnectedText = "the Rainbow Astro mount is not connected";
constexpr const char* kUnverifiedText = "identity not verified";

// 8N1 raw at `baud`, HUPCL cleared: whether toggling DTR on open or close resets the controller is unknown, so the
// probe's close and the link's open never drop it. TODO(rainbowastro-hw): DTR/RTS needs (RST-protocol.md section 9 #4).
void configure_line(struct termios& tty, speed_t baud) {
    util::make_raw_8n1(tty, baud);
    tty.c_cflag &= ~static_cast<tcflag_t>(HUPCL);
}

// A socket the peer closed or reset (decision 0009 rule 2a): poll() with no wait, so no wire I/O.
bool socket_hung_up(int fd) {
    struct pollfd pfd {};
    pfd.fd = fd;
    pfd.events = POLLRDHUP;
    if (::poll(&pfd, 1, 0) <= 0) return false;
    return (pfd.revents & (POLLRDHUP | POLLHUP | POLLERR | POLLNVAL)) != 0;
}

std::string firmware_text(int firmware) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%06d", firmware);
    return buf;
}

std::string endpoint_of(const ConnectionInfo& info) {
    if (info.type == ConnectionType::Serial) return info.port_path;
    return info.host + ":" + std::to_string(info.tcp_port);
}

bool is_digit(char c) { return c >= '0' && c <= '9'; }
bool is_letter(char c) { return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z'); }

// Digits only, between min_len and max_len of them.
std::optional<int> parse_digits(std::string_view s, std::size_t min_len, std::size_t max_len) {
    if (s.size() < min_len || s.size() > max_len) return std::nullopt;
    int value = 0;
    for (const char c : s) {
        if (!is_digit(c)) return std::nullopt;
        value = value * 10 + (c - '0');
    }
    return value;
}

// [sign] digits [. digits], always '.' (locale-free std::from_chars); a bare sign, ".5", "5." or "1e3" is refused.
std::optional<double> parse_decimal(std::string_view s, bool allow_sign) {
    if (s.empty() || s.size() > 24) return std::nullopt;
    std::size_t i = 0;
    if (s[0] == '+' || s[0] == '-') {
        if (!allow_sign) return std::nullopt;
        i = 1;
    }
    std::size_t int_digits = 0;
    std::size_t frac_digits = 0;
    bool dot = false;
    for (std::size_t j = i; j < s.size(); ++j) {
        const char c = s[j];
        if (is_digit(c)) {
            (dot ? frac_digits : int_digits) += 1;
        } else if (c == '.' && !dot) {
            dot = true;
        } else {
            return std::nullopt;
        }
    }
    if (int_digits == 0 || (dot && frac_digits == 0)) return std::nullopt;
    const std::string_view body = s[0] == '+' ? s.substr(1) : s;
    double value = 0.0;
    const auto [end, ec] = std::from_chars(body.data(), body.data() + body.size(), value);
    if (ec != std::errc{} || end != body.data() + body.size()) return std::nullopt;
    return value;
}

// "SS" or "SS.s..." below 60.
std::optional<double> parse_seconds(std::string_view s) {
    if (s.size() < 2 || !parse_digits(s.substr(0, 2), 2, 2)) return std::nullopt;
    const auto value = parse_decimal(s, false);
    if (!value || *value >= 60.0) return std::nullopt;
    return value;
}

double wrap_hours(double hours) {
    double h = std::fmod(hours, 24.0);
    if (h < 0.0) h += 24.0;
    return h;
}

double wrap_degrees(double degrees) {
    double d = std::fmod(degrees, 360.0);
    if (d < 0.0) d += 360.0;
    return d;
}

double finite_or_zero(double v) { return std::isfinite(v) ? v : 0.0; }

// "<cmd><sign>DD*MM:SS.S#" (or unsigned with `degree_width` digits): tenths of an arcsecond rounded once, then
// carried, so the seconds never read 60.0; the sign comes from the rounded value, so -0.04" goes out as "+".
// TODO(rainbowastro-hw): ':' before the seconds is the protocol PDF's form, seen on an RST-135 (fw 220406); the vendor
// driver sends '\''. Older firmware's acceptance is unknown (RST-protocol.md section 9 #24).
std::string format_dms_tenths(const char* cmd, double degrees, int degree_width, bool signed_field) {
    degrees = finite_or_zero(degrees);
    const long long tenths = std::llround(std::fabs(degrees) * 36000.0);
    const bool negative = degrees < 0.0 && tenths > 0;
    const long long deg = tenths / 36000;
    const long long min = (tenths / 600) % 60;
    const long long sec = (tenths / 10) % 60;
    const long long tenth = tenths % 10;
    char buf[64];
    if (signed_field) {
        std::snprintf(buf, sizeof(buf), "%s%c%0*lld*%02lld:%02lld.%lld#", cmd, negative ? '-' : '+', degree_width, deg,
                      min, sec, tenth);
    } else {
        std::snprintf(buf, sizeof(buf), "%s%0*lld*%02lld:%02lld.%lld#", cmd, degree_width, deg, min, sec, tenth);
    }
    return buf;
}

// "<cmd><sign>DDD*MM'SS#" with whole seconds (the site commands).
std::string format_dms_whole(const char* cmd, double degrees, int degree_width) {
    degrees = finite_or_zero(degrees);
    const long long seconds = std::llround(std::fabs(degrees) * 3600.0);
    const bool negative = degrees < 0.0 && seconds > 0;
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%s%c%0*lld*%02lld'%02lld#", cmd, negative ? '-' : '+', degree_width,
                  seconds / 3600, (seconds / 60) % 60, seconds % 60);
    return buf;
}

}  // namespace

// ── Frame assembly ─────────────────────────────────────────────────────────────────────────────────────────────

namespace detail {

bool is_reply_prefix(std::string_view two_letters) {
    if (two_letters.size() != 2) return false;
    return std::any_of(std::begin(kReplyPrefixes), std::end(kReplyPrefixes),
                       [two_letters](const char* p) { return two_letters == p; });
}

void FrameAssembler::feed(std::string_view bytes) {
    for (const char c : bytes) feed_byte(c);
}

void FrameAssembler::feed_byte(char c) {
    if (!in_frame_) {
        if (c == ':') {
            open_frame("");
        } else if (owed_acks_ > 0 && c == '1') {
            --owed_acks_;
            ++credited_acks_;
        } else if (owed_acks_ > 0 && c == '0') {
            // TODO(rainbowastro-hw): whether the mount ever answers :Sr/:Sd with '0' (INDI tests only for '1').
            --owed_acks_;
            ++refusals_;
        } else {
            ++junk_;
        }
        return;
    }
    if (holding_) {
        if (c != '#' && c != ':') {
            inner_colon_hold_ += c;
            if (inner_colon_hold_.size() == 1) {
                // A digit, a sign or any non-letter after the inner ':' is payload (":GR21:12:12.7#").
                if (!is_letter(c)) flush_hold();
                return;
            }
            if (is_reply_prefix(inner_colon_hold_)) {
                // The open bytes were a frame whose '#' never came: drop them and start the new frame.
                ++junk_;
                open_frame(std::exchange(inner_colon_hold_, std::string{}));
                return;
            }
            flush_hold();
            return;
        }
        // '#' or another ':' right after an inner ':': the held bytes were payload; handle `c` below.
        flush_hold();
        if (!in_frame_) {
            feed_byte(c);
            return;
        }
    }
    if (c == '#') {
        close_frame();
        return;
    }
    if (c == ':') {
        if (open_.size() < 2) {
            // A frame cut before its prefix was complete: restart on this ':'.
            ++junk_;
            open_frame("");
            return;
        }
        holding_ = true;
        inner_colon_hold_.clear();
        return;
    }
    append_payload(c);
}

void FrameAssembler::flush_hold() {
    holding_ = false;
    std::string held = ":" + std::exchange(inner_colon_hold_, std::string{});
    for (const char h : held) {
        append_payload(h);
        if (!in_frame_) return;
    }
}

void FrameAssembler::open_frame(std::string first_bytes) {
    in_frame_ = true;
    holding_ = false;
    inner_colon_hold_.clear();
    open_ = std::move(first_bytes);
}

void FrameAssembler::close_frame() {
    in_frame_ = false;
    holding_ = false;
    if (open_.size() < 2 || !is_letter(open_[0]) || !is_letter(open_[1])) {
        ++junk_;
        open_.clear();
        return;
    }
    ready_.push_back(RawFrame{open_.substr(0, 2), open_.substr(2)});
    open_.clear();
}

void FrameAssembler::append_payload(char c) {
    open_ += c;
    if (open_.size() > kMaxFrameLen) {
        // Overlong: drop it and resync on the next ':' (the rest of it, up to that ':', is junk).
        overflow_ = true;
        in_frame_ = false;
        holding_ = false;
        inner_colon_hold_.clear();
        open_.clear();
    }
}

std::optional<RawFrame> FrameAssembler::next_frame() {
    if (ready_.empty()) return std::nullopt;
    RawFrame frame = std::move(ready_.front());
    ready_.pop_front();
    return frame;
}

void FrameAssembler::expect_ack() { ++owed_acks_; }

bool FrameAssembler::take_ack() {
    if (credited_acks_ == 0) return false;
    --credited_acks_;
    return true;
}

bool FrameAssembler::take_refusal() {
    if (refusals_ == 0) return false;
    --refusals_;
    return true;
}

void FrameAssembler::discard_acks() {
    owed_acks_ = 0;
    credited_acks_ = 0;
    refusals_ = 0;
}

void FrameAssembler::expire_owed_acks() { owed_acks_ = 0; }

std::size_t FrameAssembler::owed_acks() const { return owed_acks_; }

std::size_t FrameAssembler::take_junk_count() { return std::exchange(junk_, 0); }

bool FrameAssembler::take_overflow() { return std::exchange(overflow_, false); }

void FrameAssembler::reset() {
    open_.clear();
    inner_colon_hold_.clear();
    in_frame_ = false;
    holding_ = false;
    overflow_ = false;
    owed_acks_ = 0;
    credited_acks_ = 0;
    refusals_ = 0;
    junk_ = 0;
    ready_.clear();
}

// ── Dispatch ──

namespace {

bool is_ct_echo(std::string_view payload) {
    // :CtA# :CtL# :CtR# :CtS# :CtM# :CtU# may be echoed as :CTx# (RST-protocol.md section 6, Tracking and rates [I]).
    // TODO(rainbowastro-hw): whether the mount echoes at all (section 9 #7, #13).
    return payload.size() == 1 && std::string_view("ALRSMU").find(payload[0]) != std::string_view::npos;
}

bool is_ct_rate(std::string_view payload) { return payload.size() == 1 && payload[0] >= '0' && payload[0] <= '3'; }

bool is_ct_temperature(std::string_view payload) { return payload.find('|') != std::string_view::npos; }

bool has_slot_digit(std::string_view prefix) { return prefix == "CU" || prefix == "CG"; }

}  // namespace

FrameClass classify_frame(const RawFrame& frame, std::string_view pending_prefix, ReplyShape shape, int preset_slot) {
    const std::string_view prefix = frame.prefix;
    if (prefix == "MM" || prefix == "CH" || prefix == "CM") return FrameClass::Event;
    if (prefix == "CT") {
        if (is_ct_echo(frame.payload)) return FrameClass::Echo;
        if (pending_prefix != "CT") return FrameClass::Unexpected;
        if (shape == ReplyShape::TrackingRate && is_ct_rate(frame.payload)) return FrameClass::Reply;
        if (shape == ReplyShape::Temperatures && is_ct_temperature(frame.payload)) return FrameClass::Reply;
        return FrameClass::Unexpected;
    }
    if (pending_prefix.empty() || prefix != pending_prefix) return FrameClass::Unexpected;
    if (has_slot_digit(prefix) && preset_slot >= 0) {
        if (frame.payload.empty() || frame.payload[0] != static_cast<char>('0' + preset_slot)) {
            return FrameClass::Unexpected;
        }
    }
    return FrameClass::Reply;
}

std::string reply_identity(std::string_view prefix, ReplyShape shape, int preset_slot) {
    std::string id(prefix);
    if (prefix == "CT") return id + (shape == ReplyShape::Temperatures ? "/temp" : "/rate");
    if (has_slot_digit(prefix) && preset_slot >= 0 && preset_slot <= 9) id += static_cast<char>('0' + preset_slot);
    return id;
}

std::string frame_identity(const RawFrame& frame) {
    std::string id = frame.prefix;
    if (frame.prefix == "CT") {
        if (is_ct_temperature(frame.payload)) return id + "/temp";
        if (is_ct_rate(frame.payload)) return id + "/rate";
        return id;
    }
    if (has_slot_digit(frame.prefix) && !frame.payload.empty() && is_digit(frame.payload[0])) id += frame.payload[0];
    return id;
}

std::string sanitize_for_log(std::string_view text) {
    std::string out(text.substr(0, 48));
    for (char& ch : out) {
        if (ch < 0x20 || ch >= 0x7f) ch = '?';
    }
    return out;
}

std::optional<MountEvent> to_event(const RawFrame& frame, std::chrono::steady_clock::time_point read_at) {
    MountEvent event;
    event.payload = frame.payload;
    event.read_at = read_at;
    if (frame.prefix == "MM") {
        // TODO(rainbowastro-hw): MML / MMU / MME are the protocol PDF's codes; only MM0 and MME were seen on hardware
        // (RST-protocol.md section 9 #8).
        event.kind = MountEvent::Kind::GotoEnded;
        if (frame.payload == "0") event.goto_end = GotoEnd::Done;
        if (frame.payload == "L") event.goto_end = GotoEnd::BelowLimit;
        if (frame.payload == "U") event.goto_end = GotoEnd::AboveLimit;
        if (frame.payload == "E") event.goto_end = GotoEnd::Cancelled;
        return event;
    }
    if (frame.prefix == "CH") {
        // Letter O is success, digit 0 the RA failure (the protocol PDF asks readers to tell them apart).
        // TODO(rainbowastro-hw): other failure payloads (RST-protocol.md section 9 #12).
        event.kind = MountEvent::Kind::HomeEnded;
        if (frame.payload == "O") event.home_end = HomeEnd::Found;
        if (frame.payload == "0") event.home_end = HomeEnd::RaFailed;
        if (frame.payload == "<") event.home_end = HomeEnd::DecFailed;
        return event;
    }
    if (frame.prefix == "CM") {
        event.kind = MountEvent::Kind::Alignment;
        return event;
    }
    return std::nullopt;
}

// ── Command builders ──

std::string format_target_ra(double hours) {
    long long tenths = std::llround(wrap_hours(finite_or_zero(hours)) * 36000.0);
    if (tenths >= 24LL * 36000) tenths -= 24LL * 36000;  // 23:59:59.96 rounds to 24:00:00.0, which is 00:00:00.0
    char buf[64];
    std::snprintf(buf, sizeof(buf), ":Sr%02lld:%02lld:%02lld.%lld#", tenths / 36000, (tenths / 600) % 60,
                  (tenths / 10) % 60, tenths % 10);
    return buf;
}

std::string format_target_dec(double degrees) { return format_dms_tenths(":Sd", degrees, 2, true); }

std::string format_target_altitude(double degrees) { return format_dms_tenths(":Sa", degrees, 2, true); }

std::string format_target_azimuth(double degrees) {
    long long tenths = std::llround(wrap_degrees(finite_or_zero(degrees)) * 36000.0);
    if (tenths >= 360LL * 36000) tenths -= 360LL * 36000;
    return format_dms_tenths(":Sz", static_cast<double>(tenths) / 36000.0, 3, false);
}

std::string format_sync(double ra_hours, double dec_degrees) {
    long long ra = std::llround(wrap_hours(finite_or_zero(ra_hours)) * 15.0 * 1000.0);
    if (ra >= 360000) ra -= 360000;  // RA x 15 >= 359.9995 folds to 000.000
    const long long dec = std::llround(finite_or_zero(dec_degrees) * 1000.0);
    const long long dec_abs = dec < 0 ? -dec : dec;
    char buf[64];
    std::snprintf(buf, sizeof(buf), ":Ck%03lld.%03lld%c%02lld.%03lld#", ra / 1000, ra % 1000, dec < 0 ? '-' : '+',
                  dec_abs / 1000, dec_abs % 1000);
    return buf;
}

std::string format_site_latitude(double degrees) { return format_dms_whole(":St", degrees, 2); }

std::string format_site_longitude(double east_degrees) {
    // West positive on the wire (RST-protocol.md section 4, Position and time).
    return format_dms_whole(":Sg", -finite_or_zero(east_degrees), 3);
}

std::string format_utc_offset(int east_hours) {
    // The wire sign is inverted relative to the handset: GMT+9 goes out as -09 ([D][H]).
    // TODO(rainbowastro-hw): confirm the inverted :SG sign (RST-protocol.md section 9 #22).
    const int wire = -east_hours;
    char buf[64];
    std::snprintf(buf, sizeof(buf), ":SG%c%02d#", wire < 0 ? '-' : '+', wire < 0 ? -wire : wire);
    return buf;
}

std::string format_local_date(int year, int month, int day) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), ":SC%02d/%02d/%02d#", month, day, ((year % 100) + 100) % 100);
    return buf;
}

std::string format_local_time(int seconds_of_day) {
    const int s = ((seconds_of_day % 86400) + 86400) % 86400;
    char buf[64];
    std::snprintf(buf, sizeof(buf), ":SL%02d:%02d:%02d#", s / 3600, (s / 60) % 60, s % 60);
    return buf;
}

std::string format_guide_preset(double times_sidereal) {
    // 0.1x to 1.0x (the wrapper refuses anything else before building).
    const long long tenths = std::clamp(std::llround(finite_or_zero(times_sidereal) * 10.0), 1LL, 10LL);
    char buf[64];
    std::snprintf(buf, sizeof(buf), ":Cu0=%lld.%lld#", tenths / 10, tenths % 10);
    return buf;
}

std::string format_speed_preset(RateSlot slot, int times_sidereal) {
    if (slot == RateSlot::Guide) return "";
    char buf[64];
    std::snprintf(buf, sizeof(buf), ":Cu%d=%04d#", static_cast<int>(slot), times_sidereal);
    return buf;
}

std::string_view select_rate_command(RateSlot slot) {
    switch (slot) {
        case RateSlot::Guide:
            return ":RG#";
        case RateSlot::Center:
            return ":RC#";
        case RateSlot::Find:
            return ":RM#";
        case RateSlot::Max:
            break;
    }
    return ":RS#";
}

std::string_view move_command(Axis axis, Direction direction) {
    if (axis == Axis::Primary) return direction == Direction::Positive ? ":Me#" : ":Mw#";
    return direction == Direction::Positive ? ":Ms#" : ":Mn#";
}

std::pair<std::string_view, std::string_view> stop_commands(Axis axis) {
    // :Qe# stops RA+, :Qw# RA-, :Qs# Dec+, :Qn# Dec- (fw >= 200625). TODO(rainbowastro-hw): whether a per-axis stop
    // stops only its own axis (RST-protocol.md section 9 #10).
    if (axis == Axis::Primary) return {":Qe#", ":Qw#"};
    return {":Qs#", ":Qn#"};
}

std::string_view tracking_rate_command(TrackingRateCode code) {
    switch (code) {
        case TrackingRateCode::Sidereal:
            return ":CtR#";
        case TrackingRateCode::Solar:
            return ":CtS#";
        case TrackingRateCode::Lunar:
            return ":CtM#";
        case TrackingRateCode::User:
            break;
    }
    return "";
}

MoveRatePlan plan_move_rate(double times_sidereal) {
    const double x = std::fabs(finite_or_zero(times_sidereal));
    if (x <= 1.0) {
        // Slot 0 (the guide preset) carries 0.1x steps, 0.1x to 1.0x.
        const long long tenths = std::clamp(std::llround(x * 10.0), 1LL, 10LL);
        return {RateSlot::Guide, static_cast<double>(tenths) / 10.0};
    }
    // Slots 1-3 carry whole multiples; the vendor driver's bands in deg/s (1x = 15"/s) pick the slot.
    // TODO(rainbowastro-hw): 1x = 15"/s per the vendor; confirm against 15.041"/s.
    const long long whole = std::clamp(std::llround(x), 1LL, 9999LL);
    const double degrees_per_second = x * 15.0 / 3600.0;
    RateSlot slot = RateSlot::Center;
    if (degrees_per_second >= 2.5) {
        slot = RateSlot::Max;
    } else if (degrees_per_second >= 0.8333) {
        slot = RateSlot::Find;
    }
    return {slot, static_cast<double>(whole)};
}

// ── Reply parsers ──

std::optional<int> parse_firmware(std::string_view payload) { return parse_digits(payload, 6, 6); }

std::optional<double> parse_ra(std::string_view payload) {
    if (payload.size() < 8 || payload[2] != ':' || payload[5] != ':') return std::nullopt;
    const auto h = parse_digits(payload.substr(0, 2), 2, 2);
    const auto m = parse_digits(payload.substr(3, 2), 2, 2);
    const auto s = parse_seconds(payload.substr(6));
    if (!h || !m || !s || *m > 59) return std::nullopt;
    double hours = *h + *m / 60.0 + *s / 3600.0;
    // Wrapped once (the vendor's rule widened to 24.0 itself). TODO(rainbowastro-hw): when the mount reports RA
    // outside [0, 24) (RST-protocol.md section 9 #17).
    if (hours >= 24.0) hours -= 24.0;
    if (hours >= 24.0) return std::nullopt;
    return hours;
}

std::optional<double> parse_signed_dms(std::string_view payload) {
    // Sign from the first character, never from the parsed degrees, so "-00*30" is -0.5. '+', '-' or unsigned.
    // TODO(rainbowastro-hw): whether a position reply ever comes unsigned (RST-protocol.md section 9 #31).
    if (payload.empty()) return std::nullopt;
    double sign = 1.0;
    std::size_t i = 0;
    if (payload[0] == '+' || payload[0] == '-') {
        sign = payload[0] == '-' ? -1.0 : 1.0;
        i = 1;
    }
    const std::size_t star = payload.find('*', i);
    if (star == std::string_view::npos) return std::nullopt;
    const auto deg = parse_digits(payload.substr(i, star - i), 1, 3);
    const std::string_view rest = payload.substr(star + 1);
    if (!deg || rest.size() < 2) return std::nullopt;
    const auto min = parse_digits(rest.substr(0, 2), 2, 2);
    if (!min || *min > 59) return std::nullopt;
    double value = *deg + *min / 60.0;
    if (rest.size() > 2) {
        if (rest[2] != '\'' && rest[2] != ':') return std::nullopt;
        const auto sec = parse_seconds(rest.substr(3));
        if (!sec) return std::nullopt;
        value += *sec / 3600.0;
    }
    return sign * value;
}

std::optional<double> parse_declination(std::string_view payload) {
    auto value = parse_signed_dms(payload);
    if (!value) return std::nullopt;
    // Beyond +-90 mirrored back over the pole (the vendor and INDIGO rule).
    // Mirrored once: a value beyond +-180 is not a declination and stays refused.
    if (*value > 90.0) {
        *value = 180.0 - *value;
    } else if (*value < -90.0) {
        *value = -180.0 - *value;
    }
    if (*value > 90.0 || *value < -90.0) return std::nullopt;
    return value;
}

std::optional<double> parse_azimuth(std::string_view payload) {
    if (payload.empty() || !is_digit(payload[0])) return std::nullopt;  // unsigned
    const auto value = parse_signed_dms(payload);
    if (!value) return std::nullopt;
    if (*value < 360.0) return value;
    if (*value < 360.0 + 0.05 / 3600.0) return 0.0;  // 360 folds to 0
    return std::nullopt;
}

std::optional<double> parse_latitude(std::string_view payload) {
    const auto value = parse_signed_dms(payload);
    if (!value || *value > 90.0 || *value < -90.0) return std::nullopt;
    return value;
}

std::optional<double> parse_longitude_east(std::string_view payload) {
    const auto west = parse_signed_dms(payload);
    if (!west || *west > 180.0 || *west < -180.0) return std::nullopt;
    return *west == 0.0 ? 0.0 : -*west;
}

std::optional<bool> parse_flag01(std::string_view payload) {
    if (payload == "0") return false;
    if (payload == "1") return true;
    return std::nullopt;
}

std::optional<TrackingRateCode> parse_tracking_rate_code(std::string_view payload) {
    if (!is_ct_rate(payload)) return std::nullopt;
    return static_cast<TrackingRateCode>(payload[0] - '0');
}

std::optional<Temperatures> parse_temperatures(std::string_view payload) {
    // TODO(rainbowastro-hw): signed or unsigned, and the field order beyond the vendor parser (RST-protocol.md
    // section 9 #14). Classified by '|', so the sign does not matter here.
    const std::size_t a = payload.find('|');
    if (a == std::string_view::npos) return std::nullopt;
    const std::size_t b = payload.find('|', a + 1);
    if (b == std::string_view::npos || payload.find('|', b + 1) != std::string_view::npos) return std::nullopt;
    const auto board = parse_decimal(payload.substr(0, a), true);
    const auto ra = parse_decimal(payload.substr(a + 1, b - a - 1), true);
    const auto dec = parse_decimal(payload.substr(b + 1), true);
    if (!board || !ra || !dec) return std::nullopt;
    return Temperatures{*board, *ra, *dec};
}

std::optional<HomeEnd> parse_home_result(std::string_view payload) {
    if (payload == "O") return HomeEnd::Found;
    if (payload == "0") return HomeEnd::RaFailed;
    if (payload == "<") return HomeEnd::DecFailed;
    return std::nullopt;
}

std::optional<AxisAngles> parse_axis_angles(std::string_view payload) {
    // TODO(rainbowastro-hw): seen on the RST-135 (fw 220406) only (RST-protocol.md section 9 #16).
    const std::size_t slash = payload.find('/');
    if (slash == std::string_view::npos) return std::nullopt;
    const auto dec_axis = parse_decimal(payload.substr(0, slash), true);
    const auto ra_axis = parse_decimal(payload.substr(slash + 1), true);
    if (!dec_axis || !ra_axis) return std::nullopt;
    return AxisAngles{*dec_axis, *ra_axis};
}

std::optional<double> parse_dec_axis_offset(std::string_view payload) {
    // "3sDDD.DDDD"; INDIGO also accepts "3=...", for which no evidence exists (RST-protocol.md section 8 #12).
    if (payload.size() < 2 || payload[0] != '3') return std::nullopt;
    return parse_decimal(payload.substr(1), true);
}

std::optional<double> parse_rate_preset(std::string_view payload, RateSlot slot) {
    const int digit = static_cast<int>(slot);
    if (payload.size() < 3 || payload[0] != static_cast<char>('0' + digit) || payload[1] != '=') return std::nullopt;
    const std::string_view body = payload.substr(2);
    if (slot == RateSlot::Guide) return parse_decimal(body, false);  // "0=0.8", x sidereal
    const auto whole = parse_digits(body, 1, 4);                     // "3=1500", whole x sidereal
    if (!whole) return std::nullopt;
    return static_cast<double>(*whole);
}

std::optional<double> parse_voltage(std::string_view payload) { return parse_decimal(payload, false); }

std::optional<LocalDate> parse_local_date(std::string_view payload) {
    if (payload.size() != 8 || payload[2] != '/' || payload[5] != '/') return std::nullopt;
    const auto m = parse_digits(payload.substr(0, 2), 2, 2);
    const auto d = parse_digits(payload.substr(3, 2), 2, 2);
    const auto y = parse_digits(payload.substr(6, 2), 2, 2);
    if (!m || !d || !y) return std::nullopt;
    const std::chrono::year_month_day ymd{std::chrono::year{2000 + *y}, std::chrono::month{static_cast<unsigned>(*m)},
                                          std::chrono::day{static_cast<unsigned>(*d)}};
    if (!ymd.ok()) return std::nullopt;
    return LocalDate{2000 + *y, *m, *d};
}

std::optional<int> parse_local_time(std::string_view payload) {
    // Local time, not sidereal time ([D][H]: :GL04:32:42# beside :GG+07#), whatever the vendor GUI calls it.
    if (payload.size() != 8 || payload[2] != ':' || payload[5] != ':') return std::nullopt;
    const auto h = parse_digits(payload.substr(0, 2), 2, 2);
    const auto m = parse_digits(payload.substr(3, 2), 2, 2);
    const auto s = parse_digits(payload.substr(6, 2), 2, 2);
    if (!h || !m || !s || *h > 23 || *m > 59 || *s > 59) return std::nullopt;
    return *h * 3600 + *m * 60 + *s;
}

std::optional<int> parse_utc_offset(std::string_view payload) {
    if (payload.empty()) return std::nullopt;
    int sign = 1;
    std::string_view digits = payload;
    if (payload[0] == '+' || payload[0] == '-') {
        sign = payload[0] == '-' ? -1 : 1;
        digits = payload.substr(1);
    }
    const auto hours = parse_digits(digits, 2, 2);
    if (!hours || *hours > 14) return std::nullopt;
    const int wire = sign * *hours;
    return wire == 0 ? 0 : -wire;  // GMT+9 reads -09
}

std::optional<MountClock> parse_mount_clock(std::string_view date_payload, std::string_view time_payload,
                                            std::string_view offset_payload) {
    const auto date = parse_local_date(date_payload);
    const auto local = parse_local_time(time_payload);
    const auto offset = parse_utc_offset(offset_payload);
    if (!date || !local || !offset) return std::nullopt;
    MountClock clock;
    clock.year = date->year;
    clock.month = date->month;
    clock.day = date->day;
    clock.seconds_of_day = *local;
    clock.utc_offset_east_hours = *offset;
    const std::chrono::sys_days days{std::chrono::year_month_day{std::chrono::year{date->year},
                                                                 std::chrono::month{static_cast<unsigned>(date->month)},
                                                                 std::chrono::day{static_cast<unsigned>(date->day)}}};
    clock.utc = std::chrono::time_point_cast<std::chrono::system_clock::duration>(days + std::chrono::seconds{*local} -
                                                                                  std::chrono::hours{*offset});
    return clock;
}

}  // namespace detail

// ── The connected link ─────────────────────────────────────────────────────────────────────────────────────────

namespace {

// At namespace scope, so their default member initialisers are usable inside Impl (default arguments, constants).

/// One exchange's outcome before the typed parse: the reply frame of a query, or the write of a command.
struct Exchange {
    ExchangeStatus status = ExchangeStatus::NotOpen;
    detail::RawFrame frame;
    std::string detail;
    std::uint64_t seq = 0;
};

/// What the waiter of a query accepts.
struct Pending {
    std::string_view prefix;
    detail::ReplyShape shape = detail::ReplyShape::Any;
    int slot = -1;
};

/// No waiter (or its reply already taken): an empty prefix classifies every frame as an echo or unexpected.
constexpr Pending kNoWaiter{};

}  // namespace

class RainbowAstroProtocolWrapper::Impl {
public:
    Impl() = default;
    ~Impl() { disconnect(); }
    Impl(const Impl&) = delete;
    Impl& operator=(const Impl&) = delete;

    // ── Connection ──

    bool connect(const ConnectionInfo& info, const std::atomic<bool>* cancel) {
        std::lock_guard<std::mutex> lock(link_mutex_);
        close_transport_locked();
        reset_session_locked();
        interrupt_.store(false);
        (void)latch_.begin_connect();  // the driver stamps the loss on its own task clock
        {
            std::lock_guard<std::mutex> info_lock(info_mutex_);
            last_connect_error_.clear();
            last_connect_stale_ = false;
            firmware_ = 0;
            endpoint_text_ = endpoint_of(info);
        }
        info_ = info;
        response_timeout_ms_ = info.response_timeout_ms > 0 ? info.response_timeout_ms : kDefaultResponseTimeoutMs;
        cancel_ = cancel != nullptr ? cancel : &interrupt_;

        std::string error;
        bool stale = false;
        const bool opened = info.type == ConnectionType::Serial ? open_serial_locked(info, error)
                                                                : open_network_locked(info, cancel, error, stale);
        if (!opened) return fail_connect_locked(error, stale);

        int firmware = 0;
        if (!identify_locked(firmware, error, stale)) return fail_connect_locked(error, stale);
        if (firmware < kMinimumFirmware) {
            // Client-facing (maintainer decision text). Not stale: a re-scan finds the same mount.
            // TODO(rainbowastro-hw): the real minimum per model (200605, 200625 or 200828; RST-protocol.md
            // section 9 #3).
            return fail_connect_locked("Rainbow Astro mount firmware " + firmware_text(kMinimumFirmware) +
                                           " or newer is required (mount reports " + firmware_text(firmware) +
                                           "); update the mount firmware",
                                       false);
        }

        identity_mode_ = false;
        owed_.clear();
        assembler_.discard_acks();
        ack_owed_until_.reset();
        if (type_ == ConnectionType::Serial) link_.clear_loss();
        cancel_ = &interrupt_;
        latch_word_ = latch_.publish_open();
        published_ = true;
        published_flag_.store(true);
        {
            std::lock_guard<std::mutex> info_lock(info_mutex_);
            firmware_ = firmware;
        }
        ALPACA_LOG_DEBUG(kLog, "Link open on " + endpoint_of(info) + ", firmware " + firmware_text(firmware));
        return true;
    }

    void disconnect() {
        std::lock_guard<std::mutex> lock(link_mutex_);
        latch_.begin_disconnect();
        close_transport_locked();
        link_.clear_loss();  // an explicit Disconnect forgets the verdict (decision 0009 rule 5)
        reset_session_locked();
        cancel_ = &interrupt_;
        std::lock_guard<std::mutex> info_lock(info_mutex_);
        firmware_ = 0;
    }

    void interrupt() { interrupt_.store(true); }

    void clear_interrupt() {
        std::lock_guard<std::mutex> lock(link_mutex_);
        interrupt_.store(false);
    }

    std::string last_connect_error() const {
        std::lock_guard<std::mutex> lock(info_mutex_);
        return last_connect_error_;
    }

    bool last_connect_failure_is_stale() const {
        std::lock_guard<std::mutex> lock(info_mutex_);
        return last_connect_stale_;
    }

    int firmware() const {
        std::lock_guard<std::mutex> lock(info_mutex_);
        return firmware_;
    }

    std::string endpoint_text() const {
        std::lock_guard<std::mutex> lock(info_mutex_);
        return endpoint_text_;
    }

    // ── Link health ──

    bool link_alive() const {
        if (!transport_open_.load() || !published_flag_.load()) return false;
        const auto word = latch_.load();
        if (!util::LostLinkLatch::is_open(word)) return false;
        std::string reason;
        {
            std::lock_guard<std::mutex> id_lock(id_mutex_);
            if (!id_path_.empty()) {
                struct stat st {};
                if (::stat(id_path_.c_str(), &st) != 0) {
                    // Only a path that is gone counts; a transient lookup error is not evidence of loss.
                    if (errno == ENOENT || errno == ENOTDIR) {
                        reason = "the adapter at " + id_path_ + " was removed";
                    }
                } else if (st.st_rdev != id_rdev_) {
                    reason = "the adapter at " + id_path_ + " was re-enumerated";
                }
            } else if (id_socket_fd_ >= 0 && socket_hung_up(id_socket_fd_)) {
                reason = "Rainbow Astro network link lost (hangup): the mount closed the connection";
            }
        }
        if (reason.empty()) return true;
        // Recorded only for the link that was checked (#1289): a Disconnect or a relink since the load has a new word.
        if (latch_.mark_lost(word, reason, now())) {
            ALPACA_LOG_WARN(kLog, "Link to the mount lost: " + reason);
        }
        return false;
    }

    std::string link_lost_reason() const { return latch_.reason(); }

    void declare_link_lost(const std::string& reason) {
        std::lock_guard<std::mutex> lock(link_mutex_);
        lose_locked(reason);
    }

    void set_task_clock(util::TaskClock& clock) { clock_.store(&clock); }

    // ── Mailbox ──

    std::vector<MountEvent> take_events() {
        std::lock_guard<std::mutex> lock(events_mutex_);
        return std::exchange(events_, std::vector<MountEvent>{});
    }

    void discard_events() {
        std::lock_guard<std::mutex> lock(events_mutex_);
        events_.clear();
    }

    // ── Exchanges ──

    template <typename T, typename Parse>
    Reply<T> query(std::string_view cmd, const Pending& pending, Parse&& parse) {
        std::lock_guard<std::mutex> lock(link_mutex_);
        return typed<T>(query_locked(cmd, pending), cmd, std::forward<Parse>(parse));
    }

    Reply<Site> read_site() {
        std::lock_guard<std::mutex> lock(link_mutex_);
        const auto lat = typed<double>(query_locked(":Gt#", {"Gt"}), ":Gt#", detail::parse_latitude);
        if (!lat.ok()) return carry<Site>(lat);
        const auto lon = typed<double>(query_locked(":Gg#", {"Gg"}), ":Gg#", detail::parse_longitude_east);
        if (!lon.ok()) return carry<Site>(lon);
        Reply<Site> out = carry<Site>(lon);
        out.value = Site{lat.value, lon.value};
        return out;
    }

    // :GC#, :GL#, then :GC# again: the date and the time are two exchanges, so the mount's local midnight can fall
    // between them and pair the old date with the new day's time (a UTC a day early). When the two dates differ,
    // midnight passed, and :GL# is read again after the second date.
    Reply<MountClock> read_clock() {
        std::lock_guard<std::mutex> lock(link_mutex_);
        const auto first_date = query_locked(":GC#", {"GC"});
        if (first_date.status != ExchangeStatus::Ok) return carry<MountClock>(first_date);
        auto time = query_locked(":GL#", {"GL"});
        if (time.status != ExchangeStatus::Ok) return carry<MountClock>(time);
        const auto date = query_locked(":GC#", {"GC"});
        if (date.status != ExchangeStatus::Ok) return carry<MountClock>(date);
        if (date.frame.payload != first_date.frame.payload) {
            time = query_locked(":GL#", {"GL"});
            if (time.status != ExchangeStatus::Ok) return carry<MountClock>(time);
        }
        const auto offset = query_locked(":GG#", {"GG"});
        if (offset.status != ExchangeStatus::Ok) return carry<MountClock>(offset);
        Reply<MountClock> out = carry<MountClock>(offset);
        const auto clock = detail::parse_mount_clock(date.frame.payload, time.frame.payload, offset.frame.payload);
        if (!clock) {
            out.status = ExchangeStatus::Malformed;
            out.detail = "the mount clock reply (:GC# '" + detail::sanitize_for_log(date.frame.payload) + "', :GL# '" +
                         detail::sanitize_for_log(time.frame.payload) + "', :GG# '" +
                         detail::sanitize_for_log(offset.frame.payload) + "') is not valid";
            return out;
        }
        out.value = *clock;
        return out;
    }

    SendResult send(std::string_view cmd) {
        std::lock_guard<std::mutex> lock(link_mutex_);
        return to_send_result(send_locked(cmd));
    }

    SendResult send_pair(std::string_view first, std::string_view second) {
        std::lock_guard<std::mutex> lock(link_mutex_);
        const Exchange a = send_locked(first);
        if (a.status != ExchangeStatus::Ok) return to_send_result(a);
        return to_send_result(send_locked(second));
    }

    SendResult send_with_ack(std::string_view cmd) {
        std::lock_guard<std::mutex> lock(link_mutex_);
        return to_send_result(send_with_ack_locked(cmd));
    }

private:
    enum class ReadStep : std::uint8_t { Data, Timeout, Cancelled, Lost };

    util::TaskClock::clock::time_point now() const { return clock_.load()->now(); }

    int read_slice_ms() const { return type_ == ConnectionType::Serial ? kSerialReadSliceMs : kDefaultTcpReadSliceMs; }

    bool cancelled() const { return interrupt_.load() || (cancel_ != nullptr && cancel_->load()); }

    // The status, detail and sequence of `from` with no value. Built in the return (no named local), so coverage
    // never reads the closing brace as a line of its own.
    template <typename T, typename From>
    static Reply<T> carry(const From& from) {
        return Reply<T>{from.status, T{}, from.detail, from.seq};
    }

    static SendResult to_send_result(const Exchange& ex) { return carry<std::monostate>(ex); }

    template <typename T, typename Parse>
    static Reply<T> typed(const Exchange& ex, std::string_view cmd, Parse&& parse) {
        Reply<T> out = carry<T>(ex);
        if (ex.status != ExchangeStatus::Ok) return out;
        auto value = parse(std::string_view(ex.frame.payload));
        if (!value) {
            out.status = ExchangeStatus::Malformed;
            out.detail = std::string(cmd) + " answered '" + detail::sanitize_for_log(ex.frame.payload) +
                         "', which is not a valid reply";
            return out;
        }
        out.value = static_cast<T>(*value);
        return out;
    }

    // ── Session state (link_mutex_ held) ──

    void reset_session_locked() {
        assembler_.reset();
        owed_.clear();
        ack_owed_until_.reset();
        identity_mode_ = true;
        identity_bytes_.clear();
        published_ = false;
        published_flag_.store(false);
        discard_events();
    }

    void close_transport_locked() {
        {
            // The id record is cleared before the close, so link_alive() never polls or stats a closing link.
            std::lock_guard<std::mutex> id_lock(id_mutex_);
            id_path_.clear();
            id_socket_fd_ = -1;
        }
        transport_open_.store(false);
        published_ = false;
        published_flag_.store(false);
        link_.close();  // keeps the loss verdict (SerialLink)
        if (socket_fd_ >= 0) {
            ::close(socket_fd_);
            socket_fd_ = -1;
        }
        network_claim_.reset();  // after the fd closes: no second entry connects while this socket is open
    }

    bool fail_connect_locked(const std::string& error, bool stale) {
        close_transport_locked();
        identity_mode_ = true;
        cancel_ = &interrupt_;
        {
            std::lock_guard<std::mutex> info_lock(info_mutex_);
            last_connect_error_ = error;
            last_connect_stale_ = stale;
            firmware_ = 0;
        }
        // Client-triggerable, so below WARNING (decision 0007 rule 9); the client gets the reason.
        ALPACA_LOG_INFO(kLog, "Connect failed: " + error);
        return false;
    }

    bool open_serial_locked(const ConnectionInfo& info, std::string& error) {
        type_ = ConnectionType::Serial;
        if (info.port_path.empty()) {
            error = "Serial port path is required";
            return false;
        }
        // A named local, not a lambda argument: gcov counts the line that holds only the exception cleanup of its
        // std::function as never run otherwise (#2896).
        const auto configure = [](struct termios& tty) { configure_line(tty, B115200); };
        util::SerialLink opened =
            util::SerialLink::open(info.port_path, util::SerialClaimKind::Link, kSerialOwner, configure, &error);
        if (!opened) return false;
        link_ = std::move(opened);
        struct stat st {};
        const bool have_node = ::fstat(link_.fd(), &st) == 0;
        {
            std::lock_guard<std::mutex> id_lock(id_mutex_);
            id_path_ = have_node ? info.port_path : std::string{};
            id_rdev_ = st.st_rdev;
        }
        transport_open_.store(true);
        return true;
    }

    bool open_network_locked(const ConnectionInfo& info, const std::atomic<bool>* cancel, std::string& error,
                             bool& stale) {
        type_ = ConnectionType::Network;
        const std::string endpoint = endpoint_of(info);
        if (info.host.empty()) {
            error = "Host IP address is required";
            return false;
        }
        if (info.tcp_port < 1 || info.tcp_port > 65535) {
            error = "tcpPort is out of range (min 1) (max 65535)";
            return false;
        }
        const auto tcp_failure = [&](const std::string& why) {
            stale = true;
            // An Auto entry reaches the access point only after no USB serial port answered: say so first.
            return std::string(info.auto_resolved ? "no Rainbow Astro mount answered on a USB serial port, and " : "") +
                   "could not connect to " + endpoint + ": " + why +
                   "; check that this server is joined to the mount's WiFi access point and the handset has WiFi "
                   "active (Menu/Communication)";
        };
        // One deadline for the lookup, the claim wait and the TCP connect (#2711).
        const auto deadline = util::TcpDeadline::in(kTcpConnectTimeoutMs);
        sockaddr_in address{};
        const std::string lookup_error =
            util::resolve_ipv4_endpoint(info.host, info.tcp_port, address, deadline, cancel);
        if (!lookup_error.empty()) {
            error = (cancel != nullptr && cancel->load()) ? kCancelledText : tcp_failure(lookup_error);
            return false;
        }
        // Every Rainbow Astro link is exclusive: the access point serves one client (RST-protocol.md section 3, WiFi).
        // An ExclusiveLink claim never waits, so it is Acquired, Held or Cancelled (never TimedOut).
        auto claim = std::make_unique<util::NetworkEndpointClaim>(kLog);
        const auto claimed =
            claim->claim(address, util::NetworkEndpointClaim::Kind::ExclusiveLink, cancel, deadline.at);
        if (claimed == util::NetworkEndpointClaim::Result::Cancelled) {
            error = kCancelledText;
            return false;
        }
        if (claimed != util::NetworkEndpointClaim::Result::Acquired) {
            error = "the Rainbow Astro mount at " + endpoint +
                    " is already in use by another entry on this server or by an auto-detect probe";
            return false;
        }
        util::TcpAddress tcp_address;
        std::memcpy(&tcp_address.storage, &address, sizeof(address));
        tcp_address.length = sizeof(address);
        const util::TcpConnectResult connected = util::connect_tcp_address(tcp_address, deadline, cancel);
        if (connected.fd < 0) {
            error = (cancel != nullptr && cancel->load()) ? kCancelledText : tcp_failure(connected.error);
            return false;
        }
        socket_fd_ = connected.fd;
        const int slice_ms = kDefaultTcpReadSliceMs;
        timeval timeout{};
        timeout.tv_sec = slice_ms / 1000;
        timeout.tv_usec = static_cast<suseconds_t>((slice_ms % 1000) * 1000);
        ::setsockopt(socket_fd_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
        ::setsockopt(socket_fd_, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
        const int one = 1;
        ::setsockopt(socket_fd_, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
        network_claim_ = std::move(claim);
        {
            std::lock_guard<std::mutex> id_lock(id_mutex_);
            id_socket_fd_ = socket_fd_;
        }
        transport_open_.store(true);
        return true;
    }

    // The identity check (maintainer decision): :AV# first. Only on an explicit endpoint, and only when :AV# is
    // silent, :AU#/:AW# and :AR# then :AV# up to three times. Never :SPH#/:SPE# (their effect is unknown). An
    // auto-resolved endpoint sends only :AV#, up to three times. Fills `firmware`, or `error` and `stale`.
    // TODO(rainbowastro-hw): what :AU#/:AW#/:AR# return and whether they persist (RST-protocol.md section 9 #1, #2).
    bool identify_locked(int& firmware, std::string& error, bool& stale) {
        const bool auto_resolved = info_.auto_resolved;
        int tries = auto_resolved ? kIdentityTries : 1;
        for (int round = 0; round < 2; ++round) {
            for (int i = 0; i < tries; ++i) {
                // No owed-reply fence during the check: a late :AV reply proves the device as well as a prompt one.
                const Exchange ex = query_locked(":AV#", {"AV"}, false);
                if (ex.status == ExchangeStatus::Ok) {
                    const auto parsed = detail::parse_firmware(ex.frame.payload);
                    if (!parsed) {
                        error = "the device on " + endpoint_of(info_) +
                                " did not identify as a Rainbow Astro mount (reply '" +
                                detail::sanitize_for_log(ex.frame.payload) + "')";
                        stale = true;
                        return false;
                    }
                    firmware = *parsed;
                    return true;
                }
                if (ex.status == ExchangeStatus::Cancelled) {
                    error = kCancelledText;
                    return false;
                }
                if (ex.status == ExchangeStatus::LinkLost) {
                    error = ex.detail;
                    return false;
                }
            }
            if (auto_resolved || round == 1) break;
            // Mode recovery on an explicit endpoint: force this interface and the Rainbow protocol.
            const Exchange mode = send_locked(type_ == ConnectionType::Serial ? ":AU#" : ":AW#");
            if (mode.status == ExchangeStatus::Ok && wait_setup_gap()) {
                const Exchange protocol = send_locked(":AR#");
                if (protocol.status == ExchangeStatus::Ok && wait_setup_gap()) {
                    tries = kIdentityTries;
                    continue;
                }
            }
            break;
        }
        // A cancel or a closed link while the mode recovery ran is not the device's answer (and never stale).
        const std::string lost = link_lost_reason();
        if (cancelled()) return fail_with(error, kCancelledText);
        if (!transport_open_.load()) return fail_with(error, lost.empty() ? "the link closed during the check" : lost);
        stale = true;
        if (!identity_bytes_.empty()) {
            error = "the device on " + endpoint_of(info_) + " did not identify as a Rainbow Astro mount (reply '" +
                    detail::sanitize_for_log(identity_bytes_) + "')";
        } else {
            error = "the device on " + endpoint_of(info_) +
                    " did not answer the Rainbow protocol identity query; set the handset to the Rainbow protocol "
                    "under Menu/Communication, and connect over the interface (USB or WiFi) the handset has active";
        }
        return false;
    }

    // kSetupGap on the steady clock, cancellable; false when cancelled.
    bool wait_setup_gap() const {
        const auto until = Clock::now() + kSetupGap;
        while (Clock::now() < until) {
            if (cancelled()) return false;
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        return !cancelled();
    }

    // Positive evidence that the transport is gone: latch it (once per link), keep the reason, close the transport.
    void lose_locked(const std::string& reason) {
        if (!transport_open_.load()) return;
        if (published_ && latch_.mark_lost(latch_word_, reason, now())) {
            ALPACA_LOG_WARN(kLog, "Link to the mount lost: " + reason);
        }
        close_transport_locked();
    }

    // Admission of one wire call: an open, identified, live link, no cancel in progress.
    bool admit_locked(std::string_view cmd, Exchange& ex) {
        const std::string reason = latch_.reason();
        if (!transport_open_.load() && reason.empty()) return refuse(ex, ExchangeStatus::NotOpen, kNotConnectedText);
        if (!transport_open_.load()) return refuse(ex, ExchangeStatus::LinkLost, reason);
        if (published_ && !latch_.is_open()) {
            // link_alive() latched a loss (an unplug or a hangup) that no exchange has acted on yet.
            close_transport_locked();
            return refuse(ex, ExchangeStatus::LinkLost, reason);
        }
        // Only the identity commands while connect() checks the device (it holds the link mutex throughout).
        if (identity_mode_ && !is_identity_command(cmd)) return refuse(ex, ExchangeStatus::NotOpen, kUnverifiedText);
        if (cancelled()) return refuse(ex, ExchangeStatus::Cancelled, "cancelled");
        // Expired fences go first, so a frame of an identity whose bound passed is accepted again.
        const auto t = Clock::now();
        for (auto it = owed_.begin(); it != owed_.end();) {
            it = it->second <= t ? owed_.erase(it) : std::next(it);
        }
        if (ack_owed_until_ && *ack_owed_until_ <= t) {
            assembler_.expire_owed_acks();
            ack_owed_until_.reset();
        }
        (void)assembler_.take_overflow();
        return true;
    }

    bool write_locked(std::string_view cmd, Exchange& ex) {
        bool ok = false;
        int err = 0;
        if (type_ == ConnectionType::Serial) {
            ok = link_.write_all(cmd.data(), cmd.size());
            err = errno;
            if (!ok && link_.lost()) {
                const std::string fault = link_.fault();
                ex.status = ExchangeStatus::LinkLost;
                ex.detail = fault.empty() ? util::serial_link_lost_text(err) : fault;
                lose_locked(ex.detail);
                return false;
            }
        } else {
            ok = util::send_all(socket_fd_, cmd.data(), cmd.size(), MSG_NOSIGNAL);
            err = errno;
            if (!ok && util::socket_hangup_errno(err)) {
                ex.status = ExchangeStatus::LinkLost;
                ex.detail = "Rainbow Astro network link lost (hangup): " + util::errno_string(err);
                lose_locked(ex.detail);
                return false;
            }
        }
        if (!ok) {
            // A write that timed out without loss evidence is one failed exchange (decision 0009 rules 2-4).
            ex.status = ExchangeStatus::NoReply;
            ex.detail = "writing " + std::string(cmd) + " failed: " + util::errno_string(err);
            return false;
        }
        ex.seq = ++wire_seq_;
        return true;
    }

    // One read of at most one slice into the assembler. The last slice before `deadline` carries the late-byte
    // grace, so the byte in flight then settles a reply.
    ReadStep read_locked(util::ReadSpec spec, Clock::time_point deadline) {
        if (cancelled()) return ReadStep::Cancelled;
        const auto slice = std::chrono::milliseconds(read_slice_ms());
        const auto t = Clock::now();
        const bool last = deadline <= t + slice;
        const auto until = last ? deadline : t + slice;
        spec.cancel = cancel_;
        if (last) {
            spec.late_byte_grace = slice;
        } else {
            spec.late_byte_grace.reset();
        }
        const util::ReadResult r = type_ == ConnectionType::Serial ? util::read_until(link_, spec, until)
                                                                   : util::read_until_socket(socket_fd_, spec, until);
        assembler_.feed(r.bytes);
        if (identity_mode_ && !r.bytes.empty()) {
            identity_bytes_ += r.bytes;
            if (identity_bytes_.size() > kIdentityQuoteCap) {
                identity_bytes_.erase(0, identity_bytes_.size() - kIdentityQuoteCap);
            }
        }
        if (r.outcome == util::ReadOutcome::LinkDead || (type_ == ConnectionType::Serial && link_.lost())) {
            std::string reason;
            if (type_ == ConnectionType::Serial) {
                reason = link_.fault();
                if (reason.empty()) reason = util::serial_link_lost_text(r.err);
            } else {
                reason = "Rainbow Astro network link lost (hangup): " + util::errno_string(r.err);
            }
            lost_reason_ = reason;
            return ReadStep::Lost;
        }
        if (r.outcome == util::ReadOutcome::Cancelled) return ReadStep::Cancelled;
        if (r.outcome == util::ReadOutcome::Timeout) return last ? ReadStep::Timeout : ReadStep::Data;
        return ReadStep::Data;
    }

    // Routes every complete frame the assembler holds: events to the mailbox, the late reply of an owed identity
    // dropped (its fence cleared), the first frame `pending` accepts into `reply`, everything else dropped at DEBUG.
    void route_locked(const Pending* pending, Exchange* reply) {
        while (auto frame = assembler_.next_frame()) {
            const std::uint64_t seq = ++wire_seq_;
            const auto read_at = Clock::now();
            if (auto event = detail::to_event(*frame, read_at)) {
                event->seq = seq;
                if (event->kind == MountEvent::Kind::Alignment) {
                    // :CN# is never sent, so a CM frame is someone else's (P section 6 Sync); logged, kept for order.
                    ALPACA_LOG_DEBUG(kLog, "Alignment frame :CM" + detail::sanitize_for_log(frame->payload) + "#");
                }
                push_event(std::move(*event));
                continue;
            }
            const std::string id = detail::frame_identity(*frame);
            if (const auto owed = owed_.find(id); owed != owed_.end()) {
                const bool late = owed->second > read_at;
                owed_.erase(owed);
                if (late) {
                    ALPACA_LOG_DEBUG(kLog, "Dropped the late " + id + " reply of a timed-out query");
                    continue;
                }
            }
            const bool waiting = pending != nullptr && reply != nullptr && reply->status != ExchangeStatus::Ok;
            const Pending& expect = waiting ? *pending : kNoWaiter;
            const detail::FrameClass cls = detail::classify_frame(*frame, expect.prefix, expect.shape, expect.slot);
            if (cls == detail::FrameClass::Reply) {
                reply->status = ExchangeStatus::Ok;
                reply->frame = std::move(*frame);
                reply->seq = seq;
                reply->detail.clear();
                continue;
            }
            ALPACA_LOG_DEBUG(kLog, std::string(cls == detail::FrameClass::Echo ? "Dropped a set echo :" : "Dropped :") +
                                       detail::sanitize_for_log(frame->prefix + frame->payload) + "#");
        }
    }

    void push_event(MountEvent event) {
        std::lock_guard<std::mutex> lock(events_mutex_);
        if (events_.size() >= kMailboxCap) {
            events_.erase(events_.begin());
            ALPACA_LOG_DEBUG(kLog, "Event mailbox full; dropped the oldest event");
        }
        events_.push_back(std::move(event));
    }

    void log_junk_locked() {
        if (const std::size_t junk = assembler_.take_junk_count(); junk > 0) {
            ALPACA_LOG_DEBUG(kLog, "Skipped " + std::to_string(junk) + " byte(s) outside a frame");
        }
    }

    // The spec of a frame read: a Terminator read on '#'; an overlong run only ends the read, the assembler judges it.
    static util::ReadSpec frame_spec() {
        util::ReadSpec spec;  // Stop::Terminator on "#" by default
        spec.max_len = kMaxFrameLen + 8;
        return spec;
    }

    // One byte at a time, so a loose '1' ack ends its wait at once (a Terminator read would wait out the deadline).
    static util::ReadSpec byte_spec() {
        util::ReadSpec spec;
        spec.stop = util::ReadSpec::Stop::Length;
        spec.length = 1;
        return spec;
    }

    // Reads until the owed reply of `identity` arrives (it is dropped) or its fence passes. Ok, Cancelled or LinkLost.
    ExchangeStatus settle_locked(const std::string& identity, Exchange& ex) {
        const auto owed = owed_.find(identity);
        if (owed == owed_.end()) return ExchangeStatus::Ok;
        const auto until = owed->second;
        while (owed_.count(identity) != 0 && Clock::now() < until) {
            const ReadStep step = read_locked(frame_spec(), until);
            route_locked(nullptr, nullptr);
            if (step == ReadStep::Lost) return fail_lost_locked(ex).status;
            if (step == ReadStep::Cancelled) return fail_cancelled(ex).status;
            if (step == ReadStep::Timeout) break;
        }
        owed_.erase(identity);
        return ExchangeStatus::Ok;
    }

    // A read that met the loss: the frames it read are routed (an event before the loss still reaches the mailbox),
    // then the link is lost with the read's reason.
    Exchange fail_lost_locked(Exchange& ex) {
        route_locked(nullptr, nullptr);
        ex.status = ExchangeStatus::LinkLost;
        ex.detail = lost_reason_;
        lose_locked(lost_reason_);
        return ex;
    }

    static Exchange fail_cancelled(Exchange& ex) { return refuse_exchange(ex, ExchangeStatus::Cancelled, "cancelled"); }

    static bool refuse(Exchange& ex, ExchangeStatus status, std::string detail) {
        (void)refuse_exchange(ex, status, std::move(detail));
        return false;
    }

    static Exchange refuse_exchange(Exchange& ex, ExchangeStatus status, std::string detail) {
        ex.status = status;
        ex.detail = std::move(detail);
        return ex;
    }

    static bool fail_with(std::string& error, std::string text) {
        error = std::move(text);
        return false;
    }

    static bool is_identity_command(std::string_view cmd) {
        return cmd == ":AV#" || cmd == ":AU#" || cmd == ":AW#" || cmd == ":AR#";
    }

    // Reads out the ack an earlier timed-out :Sr/:Sd still owes (or until its fence passes), so a late '1' never
    // satisfies the next command. Ok, Cancelled or LinkLost.
    ExchangeStatus settle_acks_locked(Exchange& ex) {
        if (!ack_owed_until_) return ExchangeStatus::Ok;
        const auto until = *ack_owed_until_;
        while (assembler_.owed_acks() > 0 && Clock::now() < until) {
            const ReadStep step = read_locked(byte_spec(), until);
            route_locked(nullptr, nullptr);
            if (step == ReadStep::Lost) return fail_lost_locked(ex).status;
            if (step == ReadStep::Cancelled) return fail_cancelled(ex).status;
            if (step == ReadStep::Timeout) break;
        }
        ack_owed_until_.reset();
        return ExchangeStatus::Ok;
    }

    // TRACE: one line per exchange, with the round trip of a query or an ack, so a slow client write can be matched to
    // the poll exchange it waited behind. The level is checked first: at 4-13 exchanges a second, INFO and DEBUG build
    // no string.
    static bool trace_on() { return logging::get_log_level() <= logging::LogLevel::Trace; }
    static std::string round_trip_text(Clock::time_point sent_at) {
        return std::to_string(std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - sent_at).count()) +
               " ms";
    }

    Exchange query_locked(std::string_view cmd, Pending pending, bool arm_fence = true) {
        Exchange ex;
        if (!admit_locked(cmd, ex)) return ex;
        route_locked(nullptr, nullptr);
        const std::string identity = detail::reply_identity(pending.prefix, pending.shape, pending.slot);
        if (settle_locked(identity, ex) != ExchangeStatus::Ok) return ex;
        if (!write_locked(cmd, ex)) return ex;
        const auto sent_at = Clock::now();
        ex.status = ExchangeStatus::NoReply;
        const auto deadline = Clock::now() + std::chrono::milliseconds(response_timeout_ms_);
        bool overflow = false;
        for (;;) {
            route_locked(&pending, &ex);
            overflow = assembler_.take_overflow() || overflow;
            if (ex.status == ExchangeStatus::Ok) break;
            if (Clock::now() >= deadline) break;
            const ReadStep step = read_locked(frame_spec(), deadline);
            if (step == ReadStep::Lost) return fail_lost_locked(ex);
            if (step == ReadStep::Cancelled) return fail_cancelled(ex);
            if (step == ReadStep::Timeout) {
                route_locked(&pending, &ex);
                overflow = assembler_.take_overflow() || overflow;
                break;
            }
        }
        log_junk_locked();
        if (ex.status == ExchangeStatus::Ok) {
            if (trace_on()) {
                ALPACA_LOG_TRACE(kLog, "CMD " + std::string(cmd) + " RESP :" + ex.frame.prefix +
                                           detail::sanitize_for_log(ex.frame.payload) + "# in " +
                                           round_trip_text(sent_at));
            }
            return ex;
        }
        if (overflow) {
            ex.status = ExchangeStatus::Overflow;
            ex.detail =
                std::string(cmd) + ": the mount sent a frame longer than " + std::to_string(kMaxFrameLen) + " bytes";
        } else {
            ex.detail = std::string(cmd) + ": no reply within " + std::to_string(response_timeout_ms_) + " ms";
        }
        if (arm_fence) owed_[identity] = Clock::now() + kOwedReplyBound;
        ALPACA_LOG_DEBUG(kLog, ex.detail);
        return ex;
    }

    // `ex` by value, filled in place (callers pass none): the caller owns it, so the closing brace has no cleanup of
    // its own (OnStep's list_dev_nodes_with_prefix()).
    Exchange send_locked(std::string_view cmd, Exchange ex = {}) {
        if (!admit_locked(cmd, ex)) return ex;
        route_locked(nullptr, nullptr);
        if (!write_locked(cmd, ex)) return ex;
        ex.status = ExchangeStatus::Ok;
        if (trace_on()) ALPACA_LOG_TRACE(kLog, "CMD " + std::string(cmd) + " (blind)");
        return ex;
    }

    // :Sr / :Sd: a bare '1' acknowledges (glued to the next frame or loose); a lone '0' while it is owed refuses.
    // TODO(rainbowastro-hw): whether the '1' comes on WiFi and on every firmware (the vendor's WiFi reader drops it by
    // skipping to ':'); without it every slew fails closed.
    Exchange send_with_ack_locked(std::string_view cmd, Exchange ex = {}) {
        if (!admit_locked(cmd, ex)) return ex;
        route_locked(nullptr, nullptr);
        if (settle_acks_locked(ex) != ExchangeStatus::Ok) return ex;
        assembler_.discard_acks();
        assembler_.expect_ack();
        if (!write_locked(cmd, ex)) {
            assembler_.discard_acks();
            return ex;
        }
        const std::uint64_t write_seq = ex.seq;
        const auto sent_at = Clock::now();
        ex.status = ExchangeStatus::NoReply;
        const auto deadline = Clock::now() + std::chrono::milliseconds(response_timeout_ms_);
        for (;;) {
            if (assembler_.take_ack()) {
                ex.status = ExchangeStatus::Ok;
                break;
            }
            if (assembler_.take_refusal()) {
                ex.status = ExchangeStatus::Refused;
                ex.detail = std::string(cmd) + ": the mount refused the target";
                break;
            }
            if (Clock::now() >= deadline) break;
            // A Timeout (the last slice) ends at the deadline: the loop top takes an ack or a refusal it read.
            const ReadStep step = read_locked(byte_spec(), deadline);
            route_locked(nullptr, nullptr);
            if (step == ReadStep::Lost) return fail_lost_locked(ex);
            if (step == ReadStep::Cancelled) return fail_cancelled(ex);
        }
        log_junk_locked();
        ex.seq = write_seq;
        if (ex.status == ExchangeStatus::Ok && trace_on()) {
            ALPACA_LOG_TRACE(kLog, "CMD " + std::string(cmd) + " ack in " + round_trip_text(sent_at));
        }
        if (ex.status == ExchangeStatus::NoReply) {
            ex.detail = std::string(cmd) + ": the mount did not acknowledge within " +
                        std::to_string(response_timeout_ms_) + " ms";
            ack_owed_until_ = Clock::now() + kOwedReplyBound;
            ALPACA_LOG_DEBUG(kLog, ex.detail);
        }
        return ex;
    }

    // ── Members ──
    // The word-sized and wider members come first and the small scalars last, each group with the lock that guards
    // it, so the object carries no avoidable padding (clang-analyzer-optin.performance.Padding).

    // Guards the transport against close and every field below that is not atomic or under its own leaf mutex.
    // Taken only by the wire calls; never held when the driver takes its state mutex.
    mutable std::mutex link_mutex_;

    ConnectionInfo info_;
    util::SerialLink link_;
    std::unique_ptr<util::NetworkEndpointClaim> network_claim_;
    const std::atomic<bool>* cancel_ = &interrupt_;
    detail::FrameAssembler assembler_;
    std::map<std::string, Clock::time_point> owed_;  ///< owed-reply fence: identity -> end of its bound
    std::optional<Clock::time_point> ack_owed_until_;
    std::uint64_t wire_seq_ = 0;
    std::string identity_bytes_;
    std::string lost_reason_;
    util::LostLinkLatch::Word latch_word_ = 0;

    std::atomic<util::TaskClock*> clock_{&util::default_task_clock()};

    // Leaf: the loss latch (decision 0009: word, reason and stamp in one step).
    mutable util::LostLinkLatch latch_;

    // Leaf: the node or socket link_alive() checks; cleared before the transport closes.
    mutable std::mutex id_mutex_;
    std::string id_path_;
    dev_t id_rdev_ = 0;

    // Leaf: connect results the getters read.
    mutable std::mutex info_mutex_;
    std::string last_connect_error_;
    std::string endpoint_text_;

    // Leaf: the unsolicited frames.
    std::mutex events_mutex_;
    std::vector<MountEvent> events_;

    // Small scalars, grouped here for packing. Under link_mutex_:
    ConnectionType type_ = ConnectionType::Serial;
    int socket_fd_ = -1;
    int response_timeout_ms_ = kDefaultResponseTimeoutMs;
    bool identity_mode_ = true;
    bool published_ = false;
    // Under id_mutex_:
    int id_socket_fd_ = -1;
    // Under info_mutex_:
    int firmware_ = 0;
    bool last_connect_stale_ = false;
    // Atomic:
    std::atomic<bool> transport_open_{false};
    std::atomic<bool> published_flag_{false};
    std::atomic<bool> interrupt_{false};
};

// ── Public wrapper ──

RainbowAstroProtocolWrapper::RainbowAstroProtocolWrapper() : impl_(std::make_unique<Impl>()) {}
RainbowAstroProtocolWrapper::~RainbowAstroProtocolWrapper() = default;

bool RainbowAstroProtocolWrapper::connect(const ConnectionInfo& info, const std::atomic<bool>* cancel) {
    return impl_->connect(info, cancel);
}
std::string RainbowAstroProtocolWrapper::last_connect_error() const { return impl_->last_connect_error(); }
bool RainbowAstroProtocolWrapper::last_connect_failure_is_stale() const {
    return impl_->last_connect_failure_is_stale();
}
void RainbowAstroProtocolWrapper::disconnect() { impl_->disconnect(); }
void RainbowAstroProtocolWrapper::interrupt() { impl_->interrupt(); }
void RainbowAstroProtocolWrapper::clear_interrupt() { impl_->clear_interrupt(); }
int RainbowAstroProtocolWrapper::firmware() const { return impl_->firmware(); }
std::string RainbowAstroProtocolWrapper::endpoint_text() const { return impl_->endpoint_text(); }

bool RainbowAstroProtocolWrapper::link_alive() const { return impl_->link_alive(); }
std::string RainbowAstroProtocolWrapper::link_lost_reason() const { return impl_->link_lost_reason(); }
void RainbowAstroProtocolWrapper::declare_link_lost(const std::string& reason) { impl_->declare_link_lost(reason); }
void RainbowAstroProtocolWrapper::set_task_clock(util::TaskClock& clock) { impl_->set_task_clock(clock); }

std::vector<MountEvent> RainbowAstroProtocolWrapper::take_events() { return impl_->take_events(); }

using detail::ReplyShape;

Reply<double> RainbowAstroProtocolWrapper::read_right_ascension() {
    return impl_->query<double>(":GR#", {"GR"}, detail::parse_ra);
}
Reply<double> RainbowAstroProtocolWrapper::read_declination() {
    return impl_->query<double>(":GD#", {"GD"}, detail::parse_declination);
}
Reply<double> RainbowAstroProtocolWrapper::read_altitude() {
    return impl_->query<double>(":GA#", {"GA"}, detail::parse_latitude);  // signed, within +-90
}
Reply<double> RainbowAstroProtocolWrapper::read_azimuth() {
    return impl_->query<double>(":GZ#", {"GZ"}, detail::parse_azimuth);
}
Reply<bool> RainbowAstroProtocolWrapper::read_slewing() {
    // TODO(rainbowastro-hw): :CL# needs fw 190322 or later; never used by the vendor driver.
    return impl_->query<bool>(":CL#", {"CL"}, detail::parse_flag01);
}
Reply<bool> RainbowAstroProtocolWrapper::read_tracking() {
    return impl_->query<bool>(":AT#", {"AT"}, detail::parse_flag01);
}
Reply<TrackingRateCode> RainbowAstroProtocolWrapper::read_tracking_rate() {
    return impl_->query<TrackingRateCode>(":Ct?#", {"CT", ReplyShape::TrackingRate}, detail::parse_tracking_rate_code);
}
Reply<bool> RainbowAstroProtocolWrapper::read_homing() {
    // TODO(rainbowastro-hw): no driver uses :AH#; its behaviour is the protocol PDF's only.
    return impl_->query<bool>(":AH#", {"AH"}, detail::parse_flag01);
}
Reply<HomeEnd> RainbowAstroProtocolWrapper::read_home_result() {
    return impl_->query<HomeEnd>(":GH#", {"GH"}, detail::parse_home_result);
}
Reply<AxisAngles> RainbowAstroProtocolWrapper::read_axis_angles() {
    return impl_->query<AxisAngles>(":CY#", {"CY"}, detail::parse_axis_angles);
}
Reply<double> RainbowAstroProtocolWrapper::read_dec_axis_offset() {
    return impl_->query<double>(":CG3#", {"CG", ReplyShape::Any, 3}, detail::parse_dec_axis_offset);
}
Reply<double> RainbowAstroProtocolWrapper::read_rate_preset(RateSlot slot) {
    static constexpr const char* kCommands[] = {":CU0#", ":CU1#", ":CU2#", ":CU3#"};
    const int index = static_cast<int>(slot);
    return impl_->query<double>(kCommands[index], {"CU", ReplyShape::Preset, index},
                                [slot](std::string_view payload) { return detail::parse_rate_preset(payload, slot); });
}
Reply<Site> RainbowAstroProtocolWrapper::read_site() { return impl_->read_site(); }
Reply<MountClock> RainbowAstroProtocolWrapper::read_clock() { return impl_->read_clock(); }
Reply<std::string> RainbowAstroProtocolWrapper::read_health() {
    // Diagnostics only: any non-empty payload. TODO(rainbowastro-hw): the :GY# format (RST-protocol.md section 9 #15).
    return impl_->query<std::string>(
        ":GY#", {"GY"}, [](std::string_view p) { return p.empty() ? std::nullopt : std::optional<std::string>(p); });
}
Reply<std::string> RainbowAstroProtocolWrapper::read_motor_power() {
    // Dec first, then RA; may exceed 0-100 (RST-protocol.md section 9 #32). Diagnostics only.
    return impl_->query<std::string>(
        ":CP#", {"CP"}, [](std::string_view p) { return p.empty() ? std::nullopt : std::optional<std::string>(p); });
}
Reply<Temperatures> RainbowAstroProtocolWrapper::read_temperatures() {
    return impl_->query<Temperatures>(":CT#", {"CT", ReplyShape::Temperatures}, detail::parse_temperatures);
}
Reply<double> RainbowAstroProtocolWrapper::read_voltage() {
    return impl_->query<double>(":Cv#", {"Cv"}, detail::parse_voltage);
}

SendResult RainbowAstroProtocolWrapper::set_target_ra(double hours) {
    return impl_->send_with_ack(detail::format_target_ra(hours));
}
SendResult RainbowAstroProtocolWrapper::set_target_dec(double degrees) {
    return impl_->send_with_ack(detail::format_target_dec(degrees));
}
SendResult RainbowAstroProtocolWrapper::set_target_altitude(double degrees) {
    // TODO(rainbowastro-hw): :Sa, :Sz and the other set commands are blind per every source (section 9 #7).
    return impl_->send(detail::format_target_altitude(degrees));
}
SendResult RainbowAstroProtocolWrapper::set_target_azimuth(double degrees) {
    return impl_->send(detail::format_target_azimuth(degrees));
}
SendResult RainbowAstroProtocolWrapper::goto_equatorial() { return impl_->send(":MS#"); }
SendResult RainbowAstroProtocolWrapper::goto_horizontal() { return impl_->send(":MA#"); }
SendResult RainbowAstroProtocolWrapper::find_home() { return impl_->send(":Ch#"); }
SendResult RainbowAstroProtocolWrapper::sync(double ra_hours, double dec_degrees) {
    return impl_->send(detail::format_sync(ra_hours, dec_degrees));
}
SendResult RainbowAstroProtocolWrapper::stop_all() {
    // TODO(rainbowastro-hw): whether :Q# also stops sidereal tracking (RST-protocol.md section 9 #10).
    return impl_->send(":Q#");
}
SendResult RainbowAstroProtocolWrapper::stop_axis(Axis axis) {
    const auto [first, second] = detail::stop_commands(axis);
    return impl_->send_pair(first, second);
}
SendResult RainbowAstroProtocolWrapper::select_rate(RateSlot slot) {
    return impl_->send(detail::select_rate_command(slot));
}
SendResult RainbowAstroProtocolWrapper::move(Axis axis, Direction direction) {
    // Mechanical: :Ms#/:Mn# raise or lower Declination by the pier side, see the driver's dec_wire_direction() (RST-135
    // ConformU 2026-12-21, firmware 260319; RST-protocol.md section 8 #1).
    return impl_->send(detail::move_command(axis, direction));
}
SendResult RainbowAstroProtocolWrapper::set_tracking(bool on) { return impl_->send(on ? ":CtA#" : ":CtL#"); }
SendResult RainbowAstroProtocolWrapper::set_tracking_rate(TrackingRateCode code) {
    const std::string_view cmd = detail::tracking_rate_command(code);
    if (cmd.empty()) {
        throw AlpacaException("The Rainbow Astro user tracking rate is never selected", AlpacaError::InvalidValue);
    }
    return impl_->send(cmd);
}
SendResult RainbowAstroProtocolWrapper::write_guide_preset(double times_sidereal) {
    if (!(times_sidereal >= 0.1 - 1e-9 && times_sidereal <= 1.0 + 1e-9)) {
        throw AlpacaException("The guide speed must be 0.1 to 1.0 x sidereal", AlpacaError::InvalidValue);
    }
    // TODO(rainbowastro-hw): accepted :Cu0= range and format (RST-protocol.md section 9 #20, #34).
    return impl_->send(detail::format_guide_preset(times_sidereal));
}
SendResult RainbowAstroProtocolWrapper::write_speed_preset(RateSlot slot, int times_sidereal) {
    if (slot == RateSlot::Guide || times_sidereal < 1 || times_sidereal > 9999) {
        throw AlpacaException("A speed preset is slot 1 to 3 at 1 to 9999 x sidereal", AlpacaError::InvalidValue);
    }
    // TODO(rainbowastro-hw): whether :Cu1-3= writes persist in flash (RST-protocol.md section 9 #19).
    return impl_->send(detail::format_speed_preset(slot, times_sidereal));
}
SendResult RainbowAstroProtocolWrapper::set_site_latitude(double degrees) {
    return impl_->send(detail::format_site_latitude(degrees));
}
SendResult RainbowAstroProtocolWrapper::set_site_longitude(double east_degrees) {
    return impl_->send(detail::format_site_longitude(east_degrees));
}
SendResult RainbowAstroProtocolWrapper::set_utc_offset(int east_hours) {
    return impl_->send(detail::format_utc_offset(east_hours));
}
SendResult RainbowAstroProtocolWrapper::set_local_date(int year, int month, int day) {
    return impl_->send(detail::format_local_date(year, month, day));
}
SendResult RainbowAstroProtocolWrapper::set_local_time(int seconds_of_day) {
    return impl_->send(detail::format_local_time(seconds_of_day));
}

// ── Auto-detect ────────────────────────────────────────────────────────────────────────────────────────────────

namespace {

// A port the probe leaves alone, logged at DEBUG.
std::optional<int> not_probed(const std::string& path, const std::string& why) {
    ALPACA_LOG_DEBUG(kLog, "Not probing " + path + ": " + why);
    return std::nullopt;
}

}  // namespace

std::optional<int> probe_rainbowastro_port(const std::string& path, int response_timeout_ms) {
    if (response_timeout_ms <= 0) response_timeout_ms = kDefaultResponseTimeoutMs;
    // One probe claim covers the echo guard and the :AV# probe (#1202): a port a connected device holds is refused
    // before anything is opened, and no other scan or connect can take it between the two.
    const auto configure_9600 = [](struct termios& tty) { configure_line(tty, B9600); };
    std::string error;
    util::SerialLink link =
        util::SerialLink::open(path, util::SerialClaimKind::Probe, kSerialOwner, configure_9600, &error);
    if (!link) return not_probed(path, error);
    // A SynScan hand controller on an FTDI cable wedges after one byte at 115200 until it is power-cycled
    // (util/synscan_handset_probe.h, synscan.instructions.md): ask for its 9600 echo first and leave the port alone
    // when it answers, as probe_skywatcher_port does. TODO(rainbowastro-hw): the effect of the 9600 "KB" bytes on a
    // Rainbow Astro controller (expected: ignored garbage at the wrong rate).
    tcflush(link.fd(), TCIOFLUSH);
    if (util::exchange_synscan_echo_on_fd(link.fd(), kSynScanEchoTimeoutMs)) {
        ALPACA_LOG_INFO(kLog, "Skipping " + path + ": a SynScan hand controller answered the echo test");
        return std::nullopt;
    }
    const auto configure_115200 = [](struct termios& tty) { configure_line(tty, B115200); };
    if (!link.reconfigure(configure_115200)) return not_probed(path, "the line could not be set to 115200");
    tcflush(link.fd(), TCIOFLUSH);  // the 9600 bytes, read at the wrong rate, are not a reply
    const std::string av = ":AV#";
    if (!link.write_all(av)) return std::nullopt;

    util::ReadSpec spec;
    spec.stop = util::ReadSpec::Stop::Terminator;
    spec.terminators = "#";
    spec.max_len = kMaxFrameLen + 8;
    detail::FrameAssembler assembler;
    const auto deadline = Clock::now() + std::chrono::milliseconds(response_timeout_ms);
    for (;;) {
        const util::ReadResult r = util::read_until(link, spec, deadline);
        assembler.feed(r.bytes);
        while (auto frame = assembler.next_frame()) {
            if (frame->prefix == "AV") return detail::parse_firmware(frame->payload);
        }
        if (r.outcome != util::ReadOutcome::Terminator && r.outcome != util::ReadOutcome::Overflow) break;
    }
    return std::nullopt;
}

std::vector<std::string> scan_rainbowastro_mounts(const catalog::AttachedDeviceRoots& roots, int response_timeout_ms) {
    // A raw node is an FTDI adapter by its sysfs USB descriptor (vendor 0403 or an FTDI manufacturer string), read
    // without opening the port; one whose descriptor cannot be read is never a candidate. That keeps Prolific (a
    // SynScan V4 handset's PL2303) and CH340 adapters out of the scan; an FTDI cable of another mount still passes,
    // which the SynScan echo guard in the probe covers. A by-id link counts by its name alone (decision 0029 rule 2),
    // so an FTDI chip with a custom descriptor string arrives through its raw node.
    const auto ftdi = [](const std::string&, const std::optional<util::UsbTtyDescriptor>& descriptor) {
        return descriptor && util::usb_tty_descriptor_matches(*descriptor, rainbowastro_usb_tokens());
    };
    const auto probe = [response_timeout_ms](const std::string& path) {
        return probe_rainbowastro_port(path, response_timeout_ms);
    };
    // Free ports are probed concurrently, and the results keep scan order with a port a connected Rainbow Astro entry
    // holds counted unprobed (empty info), so every mount keeps its index (decision 0029 rule 3, decision 0017 rule 3).
    // The shared scan logs the Found and Counted lines; the firmware of a found mount is one debug line here.
    std::vector<std::string> mounts;
    for (auto& port : util::scan_serial_ports<int>(
             roots, {kSerialOwner, rainbowastro_usb_tokens(), ftdi, "a Rainbow Astro mount", probe, kLog})) {
        if (port.info) {
            std::string message = "Rainbow Astro mount on ";
            message.append(port.path).append(" reports firmware ").append(firmware_text(*port.info));
            ALPACA_LOG_DEBUG(kLog, message);
        }
        mounts.push_back(std::move(port.path));
    }
    return mounts;
}

const std::vector<std::string>& rainbowastro_usb_tokens() {
    static const std::vector<std::string> tokens{"FTDI", "0403"};
    return tokens;
}

}  // namespace alpacacore::vendor::rainbowastro
