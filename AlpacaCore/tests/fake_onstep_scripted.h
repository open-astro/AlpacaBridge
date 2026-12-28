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

// A scripted OnStepX for the telescope tests: fixed replies to what onstep_telescope_driver.cpp asks, with knobs a case
// sets to script the reply it is about, and a log of every command. It has no motion of its own beyond the knobs;
// FakeOnStepMount (fake_onstep_mount.h) is the fake whose motion is modelled. The replies follow
// .github/instructions/onstep.instructions.md ("Commands this driver sends"); a command it does not know answers "0#".
//
// onstep_responder() serves it, framing the wire so that answer() and the log see one command per call.
//
// KNOWN PARITY GAPS (what the firmware does and this fake does not):
//   - An accepted :hP#, :hC#, :hR# or MoveAxis (:Mn#...) changes nothing in :GU#, and neither does a tracking write or
//     an accepted :MS# without `follow_goto`. The case sets the status the mount would show.
//   - `follow_goto` shows tracking off for a GOTO, also on a mount that was tracking, where the firmware keeps the
//     tracking flag; `first_goto_tracks` holds for one :MS# only. A rig that tracks sets the status from its
//     on_command hook instead.
//   - The site, clock and target writes (:St#, :Sg#, :SG#, :SL#, :SC# in the order the driver sends them at connect,
//     then :Sr#, :Sd# with a GOTO or sync) are accepted and change nothing the matching reads answer; a target counts
//     only at the next :CM#.
//   - :GA#/:GZ# do not follow the position: they answer fixed values, or what set_alt_az() or a :CM# sync pair says.
//   - :GVC# answers the unknown-command "0#": a firmware without the command sends no reply at all.
//   - The OnStepX-only reads (:GXEE#, :GX94#, :GXE9#...) are answered whatever `version` says; OnStep 4.x answers "0".
//   - Only refuse() leaves a refusal's code for :GE#. A refusal scripted another way (`ms_reply`, `sg_reply`, script())
//     and an unknown command leave 00. An accepted park or unpark leaves 25 on OnStep 4.x too, which has no 25.
//   - All connections share one :GE# code: the firmware keeps one per command channel.
//   - A command `mute` swallows does not replace the :GE# code: the mount never saw it.

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

#include "fake_mount_server.h"
#include "fake_task_clock.h"

namespace alpacacore::test {

// #2241: the fake mount's offset motion. The rate offsets are arcseconds per sidereal second (:SXTR/:SXTD, OnStepX
// Mount.command.cpp), a sidereal second being this many SI seconds, and the mount moves in whole steps of this many
// arcseconds on each axis (the TeSeek HM-17's 7182.222 steps per degree, :GXA1#/:GXA2#).
constexpr double kSiSecondsPerSiderealSecond = 0.9972695663;
constexpr double kStepArcsec = 0.5;
constexpr double kRaAxisArcsecPerHour = 54000.0;  // 15 x 3600: RA is compared as the axis steps

// "HH:MM:SS.SSSS#" and "sDD*MM:SS.SSS#", the high-precision :GRa#/:GDe# replies, rounded to their last digit. The
// parsers answer NaN for a reply that does not parse (they run on the fake's thread too, where no REQUIRE may).
inline std::string format_ra_reply(double hours) {
    constexpr long long kPerHour = 3600LL * 10000LL;
    long long total = std::llround(hours * static_cast<double>(kPerHour)) % (24LL * kPerHour);
    if (total < 0) total += 24LL * kPerHour;
    char out[40];
    std::snprintf(out, sizeof(out), "%02lld:%02lld:%02lld.%04lld#", total / kPerHour, total / 600000LL % 60LL,
                  total / 10000LL % 60LL, total % 10000LL);
    return out;
}
inline std::string format_dec_reply(double degrees) {
    const long long total = std::llround(std::fabs(degrees) * 3600.0 * 1000.0);
    char out[40];
    std::snprintf(out, sizeof(out), "%c%02lld*%02lld:%02lld.%03lld#", degrees < 0.0 ? '-' : '+', total / 3600000LL,
                  total / 60000LL % 60LL, total / 1000LL % 60LL, total % 1000LL);
    return out;
}

// The :Sr/:Sd target text back to hours and degrees (NaN when it does not parse).
inline double parse_ra_reply(const std::string& text) {
    int h = 0;
    int m = 0;
    double sec = 0.0;
    if (std::sscanf(text.c_str(), "%d:%d:%lf", &h, &m, &sec) != 3) return std::numeric_limits<double>::quiet_NaN();
    return h + m / 60.0 + sec / 3600.0;
}
inline double parse_dec_reply(const std::string& text) {
    char sign = '+';
    int d = 0;
    int m = 0;
    double sec = 0.0;
    if (std::sscanf(text.c_str(), "%c%d*%d:%lf", &sign, &d, &m, &sec) != 4) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    const double value = d + m / 60.0 + sec / 3600.0;
    return sign == '-' ? -value : value;
}

// A reply every rig states. It has no default constructor, so a scenario that leaves one out does not compile.
struct StatedReply {
    std::string text;
    StatedReply(const char* reply) : text(reply) {}
};

// The controller a rig starts from: the replies whose value decides what a case tests. No '#', except in `status`.
struct OnStepScenario {
    StatedReply product;          // :GVP#, "OnStep" or "On-Step"
    StatedReply version;          // :GVN#, "10.23a"; a major below 10 is OnStep 4.x
    StatedReply coordinate_mode;  // :GXEE#, a bare digit; empty: no reply
    StatedReply status;           // :GU#, with its '#'
    StatedReply local_time;       // :GL#
    StatedReply local_date;       // :GC#
    StatedReply utc_offset;       // :GG#
};
static_assert(!std::is_default_constructible_v<OnStepScenario>);

// An OnStepX that answers what the driver asks, in the state its scenario names, and counts every exchange.
struct ScriptedOnStep {
    explicit ScriptedOnStep(OnStepScenario stated)
        : product(std::move(stated.product.text)),
          local_time(std::move(stated.local_time.text)),
          local_date(std::move(stated.local_date.text)),
          utc_offset(std::move(stated.utc_offset.text)),
          version(std::move(stated.version.text)),
          gxee(std::move(stated.coordinate_mode.text)),
          status(std::move(stated.status.text)) {}

    const std::string product;     // :GVP#
    const std::string local_time;  // :GL#
    const std::string local_date;  // :GC#
    const std::string utc_offset;  // :GG#
    std::atomic<int> exchanges{0};
    std::atomic<int> latency_ms{0};
    std::atomic<bool> mute{false};
    std::atomic<bool> garble_site{false};
    std::atomic<int> ra_seconds{0};  // :GRa# answers 12:00:<ra_seconds>
    // The GOTO follows the firmware (OnStepX Goto.cpp): :MS# shows a GOTO running, with tracking on for the first one
    // after a boot (first_goto_tracks, used once) and off otherwise; :ST0# and :Te# change the tracking the status
    // shows. Its end is the test's (end_goto()).
    std::atomic<bool> follow_goto{false};
    std::atomic<bool> first_goto_tracks{false};
    std::atomic<bool> garble_position{false};  // :GRa# answers something that does not parse
    std::atomic<bool> garble_altaz{false};     // :GA# answers something that does not parse
    std::atomic<bool> block_status{false};     // :GU# holds its reply until this is cleared
    std::atomic<bool> handshake_only{false};   // answers the handshake and nothing else (not :GU#, position, Alt/Az)
    std::atomic<bool> silent_gt{false};        // :GT# gets no reply, so its read times out; the link stays up
    std::atomic<bool> silent_status{false};    // :GU# gets no reply, so its read times out
    std::atomic<bool> overlong_goto{false};    // :MS# answers more than one reply may hold, so its send throws
    std::atomic<int> alt_seconds{0};           // :GA# answers +45*00:<alt_seconds>
    // Ends a bare-digit reply ("0", "1", the :MS# digit) with a '#', which the driver's read takes at once instead of
    // waiting out its 100 ms idle gap (#3274); the digit read is the same. For cases that do not test the ack framing.
    std::atomic<bool> hash_acks{false};
    std::mutex mutex;
    // Under `mutex`: when set, :GA# and :GZ# answer these instead of the fixed values, and a :CM# sync replaces
    // them with the sync_* pair (the mount's Alt/Az follow the synced position). Without a pair, :CM# changes nothing.
    std::string alt_text;
    std::string az_text;
    // The :Sr/:Sd target, under `mutex`; a :CM# sync makes it the position :GRa#/:GDe# answer.
    double target_ra = std::numeric_limits<double>::quiet_NaN();
    double target_dec = std::numeric_limits<double>::quiet_NaN();
    std::string sync_alt_text;
    std::string sync_az_text;
    // The pier-side settings (#2179), under `mutex`. An empty reply is answered like an unknown command ("0#").
    std::string version;            // :GVN#
    std::string gxee;               // :GXEE# coordinate mode, a bare digit
    std::string sg_reply = "1";     // :Sg# site longitude write, a bare digit
    std::string gx96;               // :GX96# preferred side, E/W/B/A; empty: not answered
    std::string gx94 = "2";         // :GX94# flips switch, "<n>" on, "<n> N" off
    std::string gxe9 = "60";        // :GXE9# east meridian limit, minutes
    std::string gxea = "60";        // :GXEA# west meridian limit, minutes
    std::string gxee_min = "-180";  // :GXEe# RA-axis minimum, degrees
    std::string gxee_max = "180";   // :GXEw# RA-axis maximum, degrees
    std::string ms_reply = "0";     // :MS#
    // The rate commands (#2214), under `mutex`. An empty reply is answered like an unknown command ("0#").
    std::string gt;                // :GT# tracking rate in Hz ("0" when not tracking)
    std::string gxtr;              // :GXTR# RA rate offset; :SXTR,n# stores its value here
    std::string gxtd;              // :GXTD# Dec rate offset; :SXTD,n# stores its value here
    std::string gx90;              // :GX90# pulse-guide rate
    std::string mn_reply = "0";    // :MNe#/:MNw# (empty: no reply)
    std::string ra_text;           // :GRa# when not empty
    std::string gxef = "0";        // :GXEF# tangent arm, a bare digit
    std::string gxeg = "0";        // :GXEG# sector gear, a bare digit
    std::string gx93;              // :GX93# base slew period, us/step (empty: "0#")
    std::string gxe4;              // :GXE4# axis 1 steps per degree (empty: "0#")
    std::string dec_text;          // :GDe# when not empty
    std::string status;            // :GU# (under `mutex`)
    std::vector<std::string> log;  // under `mutex`
    FakeMountServer::Source source;
    // Replies a case states instead of the table's, by command prefix (under `mutex`; script(), refuse(), unscript()),
    // each with the code it leaves for :GE#. A new one-reply scenario goes here, not into another knob above.
    struct ScriptedReply {
        std::string text;
        std::string code;
    };
    std::map<std::string, ScriptedReply> scripted;
    // What :GE# answers: the code the command before it left (OnStepX ProcessCmds.cpp:156, af1d26bf). Under `mutex`.
    std::string last_error = "00#";
    // Runs on the server thread for each command before it is answered (under `mutex` to set, called outside it).
    std::function<void(const std::string&)> on_command;
    // #2241: with `offsets_move` set, :GRa#/:GDe# move with the virtual clock at the offsets :SXTR/:SXTD stored (in
    // gxtr/gxtd), in whole kStepArcsec steps of each axis; `stall_ra`/`stall_dec` stop an axis while its offset still
    // reads back. The motion is under `mutex`; `clock` is the Rig's.
    std::atomic<bool> offsets_move{false};
    std::atomic<bool> stall_ra{false};
    std::atomic<bool> stall_dec{false};
    std::atomic<const FakeTaskClock*> clock{nullptr};
    double ra_motion_arcsec = 0.0;
    double dec_motion_arcsec = 0.0;
    std::optional<FakeTaskClock::clock::time_point> motion_at;

    // The motion up to now at the stored offsets. Under `mutex`.
    void advance_motion_locked() {
        const auto now = clock.load()->now();
        if (motion_at) {
            const double sidereal =
                std::chrono::duration<double>(now - *motion_at).count() / kSiSecondsPerSiderealSecond;
            if (!stall_ra.load()) ra_motion_arcsec += std::strtod(gxtr.c_str(), nullptr) * sidereal;
            if (!stall_dec.load()) dec_motion_arcsec += std::strtod(gxtd.c_str(), nullptr) * sidereal;
        }
        motion_at = now;
    }
    // The whole steps the axis has made.
    static double stepped(double arcsec) { return std::trunc(arcsec / kStepArcsec) * kStepArcsec; }
    // What :GRa#/:GDe# answer now with the motion on. Under `mutex`.
    std::string moving_ra_locked() {
        advance_motion_locked();
        double base = 12.0 + ra_seconds.load() / 3600.0;
        if (!ra_text.empty()) base = parse_ra_reply(ra_text);
        return format_ra_reply(base + stepped(ra_motion_arcsec) / kRaAxisArcsecPerHour);
    }
    std::string moving_dec_locked() {
        advance_motion_locked();
        const double base = dec_text.empty() ? 45.0 : parse_dec_reply(dec_text);
        return format_dec_reply(std::clamp(base + stepped(dec_motion_arcsec) / 3600.0, -90.0, 90.0));
    }
    // The position :GRa#/:GDe# would answer now, without counting an exchange.
    double ra_now() {
        std::lock_guard<std::mutex> lock(mutex);
        return parse_ra_reply(moving_ra_locked());
    }
    double dec_now() {
        std::lock_guard<std::mutex> lock(mutex);
        return parse_dec_reply(moving_dec_locked());
    }
    // The mount's position, without the motion so far (which goes on from here).
    void set_position(double ra_hours, double dec_degrees) {
        std::lock_guard<std::mutex> lock(mutex);
        ra_text = format_ra_reply(ra_hours);
        dec_text = format_dec_reply(dec_degrees);
    }
    // Offsets set at the mount by something other than this driver (a handset, another client), from now on.
    void set_offsets_elsewhere(const std::string& ra, const std::string& dec) {
        std::lock_guard<std::mutex> lock(mutex);
        advance_motion_locked();
        gxtr = ra;
        gxtd = dec;
    }

    void set_on_command(std::function<void(const std::string&)> hook) {
        std::lock_guard<std::mutex> lock(mutex);
        on_command = std::move(hook);
    }
    // Every command that starts with `prefix` gets `reply` (empty: none) until unscript(prefix). The longest matching
    // prefix wins. A scripted reply skips the table: its side effects (a :CM# sync, a followed GOTO) and its knobs.
    // `mute`, `hash_acks` and `latency_ms` still apply.
    void script(const std::string& prefix, const std::string& reply) {
        std::lock_guard<std::mutex> lock(mutex);
        scripted[prefix] = {reply, "00#"};
    }
    void unscript(const std::string& prefix) {
        std::lock_guard<std::mutex> lock(mutex);
        scripted.erase(prefix);
    }
    // Every command that starts with `prefix` is refused until unscript(prefix): the mount answers it '0', and the :GE#
    // right after it `code` ("22#").
    void refuse(const std::string& prefix, const std::string& code) {
        std::lock_guard<std::mutex> lock(mutex);
        scripted[prefix] = {"0", code};
    }
    void set_gt(const std::string& hz) {
        std::lock_guard<std::mutex> lock(mutex);
        gt = hz;
    }
    void set_status(const std::string& s) {
        std::lock_guard<std::mutex> lock(mutex);
        status = s;
    }
    // The GOTO ends, with the tracking the status shows.
    void end_goto() {
        std::lock_guard<std::mutex> lock(mutex);
        status = status.rfind('n', 0) == 0 ? "nNpEW180#" : "NpEW180#";
    }
    // Where :GA# and :GZ# say the mount is.
    void set_alt_az(const std::string& alt, const std::string& az) {
        std::lock_guard<std::mutex> lock(mutex);
        alt_text = alt;
        az_text = az;
    }
    // count(), commands() and clear_log() first wait until the fake has every command the driver sent: the driver does
    // not wait for a command with no reply (:Q#, :Qe#, :Mn#), so on a busy host it goes on before the fake reads it.
    std::size_t count(const std::string& prefix) {
        source.wait_received();
        std::lock_guard<std::mutex> lock(mutex);
        return static_cast<std::size_t>(
            std::count_if(log.begin(), log.end(), [&](const std::string& c) { return c.rfind(prefix, 0) == 0; }));
    }
    // The commands sent so far, in order.
    std::vector<std::string> commands() {
        source.wait_received();
        std::lock_guard<std::mutex> lock(mutex);
        return log;
    }
    void clear_log() {
        source.wait_received();
        std::lock_guard<std::mutex> lock(mutex);
        log.clear();
    }
    // The mount points at hour angle `ha_hours` and Dec `dec_degrees`, for a driver whose sidereal time is `lst`.
    void point_at(double lst_hours, double ha_hours, double dec_degrees) {
        double ra = std::fmod(lst_hours - ha_hours, 24.0);
        if (ra < 0.0) ra += 24.0;
        const double total_seconds = std::round(ra * 3600.0 * 10000.0) / 10000.0;
        const int hours = static_cast<int>(total_seconds / 3600.0);
        const int minutes = static_cast<int>((total_seconds - hours * 3600.0) / 60.0);
        const double seconds = total_seconds - hours * 3600.0 - minutes * 60.0;
        char out[40];
        std::snprintf(out, sizeof(out), "%02d:%02d:%07.4f#", hours, minutes, seconds);
        const double abs_dec = std::fabs(dec_degrees);
        const int dec_d = static_cast<int>(abs_dec);
        char dec_out[40];
        std::snprintf(dec_out, sizeof(dec_out), "%c%02d*%02d:%06.3f#", dec_degrees < 0 ? '-' : '+', dec_d,
                      static_cast<int>((abs_dec - dec_d) * 60.0), std::fmod((abs_dec - dec_d) * 3600.0, 60.0));
        std::lock_guard<std::mutex> lock(mutex);
        ra_text = out;
        dec_text = dec_out;
    }

    std::string answer(const std::string& chunk) {
        {
            std::lock_guard<std::mutex> lock(mutex);
            // Every command replaces the code, :GE# included. An accepted :hP# or :hR# leaves 25, CE_1 (OnStepX
            // Park.command.cpp:18 and :31, af1d26bf); :hC# and the rest leave 00.
            const bool leaves_ce_1 = chunk.rfind(":hP", 0) == 0 || chunk.rfind(":hR", 0) == 0;
            const std::string code_before = std::exchange(last_error, leaves_ce_1 ? "25#" : "00#");
            // Of two prefixes of one command the longer sorts last, so the longest match comes first in reverse.
            for (auto it = scripted.rbegin(); it != scripted.rend(); ++it) {
                if (chunk.rfind(it->first, 0) != 0) continue;
                last_error = it->second.code;
                return it->second.text;
            }
            if (chunk.rfind(":GE", 0) == 0) return code_before;
        }
        if (chunk.rfind(":GVP", 0) == 0) return product + "#";
        if (chunk.rfind(":GVN", 0) == 0) {
            std::lock_guard<std::mutex> lock(mutex);
            return version + "#";
        }
        if (chunk.rfind(":GXEE", 0) == 0) {
            std::lock_guard<std::mutex> lock(mutex);
            return gxee;
        }
        if (chunk.rfind(":GXEF", 0) == 0 || chunk.rfind(":GXEG", 0) == 0) {
            std::lock_guard<std::mutex> lock(mutex);
            return chunk.rfind(":GXEF", 0) == 0 ? gxef : gxeg;  // bare, no '#'
        }
        if (chunk.rfind(":GX96", 0) == 0 || chunk.rfind(":GX94", 0) == 0 || chunk.rfind(":GXE9", 0) == 0 ||
            chunk.rfind(":GXEA", 0) == 0 || chunk.rfind(":GXEe", 0) == 0 || chunk.rfind(":GXEw", 0) == 0) {
            std::lock_guard<std::mutex> lock(mutex);
            const std::string& value = chunk.rfind(":GX96", 0) == 0   ? gx96
                                       : chunk.rfind(":GX94", 0) == 0 ? gx94
                                       : chunk.rfind(":GXE9", 0) == 0 ? gxe9
                                       : chunk.rfind(":GXEA", 0) == 0 ? gxea
                                       : chunk.rfind(":GXEe", 0) == 0 ? gxee_min
                                                                      : gxee_max;
            return value.empty() ? "0#" : value + "#";
        }
        if (silent_status.load() && chunk.rfind(":GU", 0) == 0) return "";
        if (silent_gt.load() && chunk.rfind(":GT", 0) == 0) return "";
        if (overlong_goto.load() && chunk.rfind(":MS", 0) == 0) return std::string(65600, '0');
        if (handshake_only.load()) {
            if (chunk.rfind(":GU", 0) == 0) return "";  // no reply: the status parser would take "?#"
            if (chunk.rfind(":GR", 0) == 0 || chunk.rfind(":GD", 0) == 0 || chunk.rfind(":GA", 0) == 0 ||
                chunk.rfind(":GZ", 0) == 0) {
                return "?#";
            }
        }
        if (chunk.rfind(":GU", 0) == 0) {
            while (block_status.load()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
            std::lock_guard<std::mutex> lock(mutex);
            return status;
        }
        if (chunk.rfind(":GRa", 0) == 0) {
            if (garble_position.load()) return "?#";
            {
                std::lock_guard<std::mutex> lock(mutex);
                if (offsets_move.load()) return moving_ra_locked();
                if (!ra_text.empty()) return ra_text;
            }
            char out[32];
            std::snprintf(out, sizeof(out), "12:00:%02d.0000#", ra_seconds.load());
            return out;
        }
        if (chunk.rfind(":GDe", 0) == 0) {
            std::lock_guard<std::mutex> lock(mutex);
            if (offsets_move.load()) return moving_dec_locked();
            return dec_text.empty() ? "+45*00:00.000#" : dec_text;
        }
        if (chunk.rfind(":GA", 0) == 0) {
            if (garble_altaz.load()) return "?#";
            {
                std::lock_guard<std::mutex> lock(mutex);
                if (!alt_text.empty()) return alt_text;
            }
            char out[32];
            std::snprintf(out, sizeof(out), "+45*00:%02d#", alt_seconds.load());
            return out;
        }
        if (chunk.rfind(":GZ", 0) == 0) {
            std::lock_guard<std::mutex> lock(mutex);
            return az_text.empty() ? "180*00:00#" : az_text;
        }
        if (chunk.rfind(":GL", 0) == 0) return local_time + "#";
        if (chunk.rfind(":GC", 0) == 0) return local_date + "#";
        if (chunk.rfind(":GG", 0) == 0) return utc_offset + "#";
        if (chunk.rfind(":Gt", 0) == 0) return garble_site.load() ? "?#" : "+40*30#";
        if (chunk.rfind(":Gg", 0) == 0) return garble_site.load() ? "?#" : "+074*00#";
        if (chunk.rfind(":Gh", 0) == 0) return "-10*#";
        if (chunk.rfind(":Go", 0) == 0) return "90*#";
        if (chunk.rfind(":GT", 0) == 0 || chunk.rfind(":GXTR", 0) == 0 || chunk.rfind(":GXTD", 0) == 0 ||
            chunk.rfind(":GX90", 0) == 0 || chunk.rfind(":GX93", 0) == 0 || chunk.rfind(":GXE4", 0) == 0) {
            std::lock_guard<std::mutex> lock(mutex);
            const std::string& value = chunk.rfind(":GT", 0) == 0     ? gt
                                       : chunk.rfind(":GXTR", 0) == 0 ? gxtr
                                       : chunk.rfind(":GXTD", 0) == 0 ? gxtd
                                       : chunk.rfind(":GX93", 0) == 0 ? gx93
                                       : chunk.rfind(":GXE4", 0) == 0 ? gxe4
                                                                      : gx90;
            return value.empty() ? "0#" : value + "#";
        }
        if (chunk.rfind(":SXTR,", 0) == 0 || chunk.rfind(":SXTD,", 0) == 0) {
            std::lock_guard<std::mutex> lock(mutex);
            // The firmware clamps at +/-1800 and reads back eight decimals (Mount.command.cpp, af1d26bf).
            const double value = std::clamp(std::strtod(chunk.c_str() + 6, nullptr), -1800.0, 1800.0);
            if (offsets_move.load()) advance_motion_locked();  // the old offset up to now, the new one from here
            char text[40];
            std::snprintf(text, sizeof(text), "%.8f", value);
            (chunk[4] == 'R' ? gxtr : gxtd) = text;
            return "1";
        }
        if (chunk.rfind(":TQ", 0) == 0 || chunk.rfind(":TL", 0) == 0 || chunk.rfind(":TS", 0) == 0 ||
            chunk.rfind(":TK", 0) == 0) {
            return "";  // no reply (Mount.command.cpp, af1d26bf)
        }
        if (chunk == ":ST0#" && follow_goto.load()) {
            std::lock_guard<std::mutex> lock(mutex);
            if (status.rfind('n', 0) != 0) status = "n" + status;
            return "1";
        }
        if (chunk.rfind(":CM", 0) == 0) {
            std::lock_guard<std::mutex> lock(mutex);
            if (!std::isnan(target_ra) && !std::isnan(target_dec)) {
                // The synced position is where the mount is now: the offsets' motion goes on from it, not on top of
                // the motion made before the sync (the driver reads the position back after a sync, #3624).
                if (offsets_move.load()) {
                    advance_motion_locked();
                    ra_motion_arcsec = 0.0;
                    dec_motion_arcsec = 0.0;
                }
                ra_text = format_ra_reply(target_ra);
                dec_text = format_dec_reply(target_dec);
            }
            if (!sync_alt_text.empty()) alt_text = sync_alt_text;
            if (!sync_az_text.empty()) az_text = sync_az_text;
            return "N/A#";
        }
        if (chunk.rfind(":Te", 0) == 0) {  // tracking enable (OnStepX): a bare digit
            if (follow_goto.load()) {
                std::lock_guard<std::mutex> lock(mutex);
                if (status.rfind('n', 0) == 0) status.erase(0, 1);
            }
            return "1";
        }
        if (chunk.rfind(":MS", 0) == 0) {
            std::lock_guard<std::mutex> lock(mutex);
            if (follow_goto.load() && ms_reply == "0") {
                status = first_goto_tracks.exchange(false) ? "pEW180#" : "npEW180#";
            }
            return ms_reply;
        }
        if (chunk.rfind(":MN", 0) == 0) {
            std::lock_guard<std::mutex> lock(mutex);
            return mn_reply;
        }
        if (chunk.rfind(":Q", 0) == 0 || chunk.rfind(":M", 0) == 0 || chunk.rfind(":R", 0) == 0) return "";
        if (chunk.rfind(":hC", 0) == 0) return "";
        if (chunk.rfind(":Sg", 0) == 0) {
            std::lock_guard<std::mutex> lock(mutex);
            return sg_reply;
        }
        if (chunk.rfind(":Sr", 0) == 0 || chunk.rfind(":Sd", 0) == 0) {
            std::lock_guard<std::mutex> lock(mutex);
            if (chunk[2] == 'r') {
                target_ra = parse_ra_reply(chunk.substr(3));
            } else {
                target_dec = parse_dec_reply(chunk.substr(3));
            }
            return "1";
        }
        if (chunk.rfind(":S", 0) == 0 || chunk.rfind(":h", 0) == 0) return "1";
        return "0#";
    }

    std::string reply(const std::string& chunk) {
        exchanges.fetch_add(1);
        source.note();
        std::function<void(const std::string&)> hook;
        {
            std::lock_guard<std::mutex> lock(mutex);
            log.push_back(chunk);
            hook = on_command;
        }
        // The command is in the log: from here on a hook, a held status or a slow reply does not hold count().
        if (hook || block_status.load() || latency_ms.load() > 0) FakeMountServer::note_taken();
        if (hook) hook(chunk);
        if (mute.load()) return "";
        std::string r = answer(chunk);
        if (hash_acks.load() && r.size() == 1 && std::isdigit(static_cast<unsigned char>(r[0])) != 0) r += '#';
        if (!r.empty() && latency_ms.load() > 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(latency_ms.load()));
        }
        return r;
    }
};

/// The function a FakeMountServer hands each received chunk to. It keeps `mount` alive.
inline FakeMountServer::Responder onstep_responder(std::shared_ptr<ScriptedOnStep> mount) {
    return FakeMountServer::hash_terminated(
        [mount = std::move(mount)](const std::string& command) { return mount->reply(command); });
}

}  // namespace alpacacore::test
