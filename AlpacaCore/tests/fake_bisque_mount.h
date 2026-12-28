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

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <iterator>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "fake_mount_motion_model.h"

namespace alpacacore::test {

/**
 * Stateful TheSkyX stand-in for the Bisque driver tests (issue #865). Plug
 * responder() into a FakeMountServer: it keeps the parked and slewing state
 * the driver's JavaScript calls change, so a park or a slew runs to
 * completion without a canned reply per call.
 *
 * A park or slew is "in flight" until the driver has polled for it
 * `park_polls_needed` / `slew_polls_needed` times; a poll count of zero makes
 * the first poll report completion. fail_slew_polls > 0 makes that many
 * IsSlewComplete polls answer a TheSkyX error first. `slew_complete_queries` counts every IsSlewComplete query,
 * answered or not, and a SlewToRaDec never resets it (`slew_polls` restarts at each slew).
 *
 * `latency_ms` > 0 delays every reply by that many real milliseconds, and `transactions` counts every command the
 * fake answers (or drops), so a case can tell a getter that asked TheSkyX from one served from memory. `mute`
 * makes the fake drop every command after the handshake with no reply, as a TheSkyX that stopped answering.
 * `pier_west` is what the Pier Side query answers (1 = west of the pier).
 *
 * `set_tracking_ms`, `position_ms`, `is_parked_ms` and `slew_complete_ms` delay only the SetTracking, GetRaDec,
 * IsParked and IsSlewComplete replies by that many real milliseconds (on top of `latency_ms`), as a TheSkyX stuck in
 * one call. `find_home_ms` is how long a FindHome runs: after an asynchronous one IsSlewComplete answers 0 until it has
 * passed; any other FindHome holds its reply that long, as TheSkyX's in-script home loop holds the link.
 * `set_tracking_commands` counts the SetTracking commands the fake answers.
 *
 * Sync(ra, dec) moves the position the fake reports to the synced coordinates. With `land_on_target` set, a
 * SlewToRaDec also moves it there once the slew reports complete, as a mount arriving on its target does (off by
 * default: most cases read the fixed position).
 *
 * A DirectGuide pulse adds `guide_ra_step_hours` to the reported RA. `guide_commands` counts every DirectGuide and
 * `guide_ms` delays its reply by that many real milliseconds. `find_home_commands` counts every FindHome; while
 * `fail_find_home` > 0 a FindHome answers a TheSkyX error (the count drops by one).
 *
 * `on_move_start`, when set, runs on the server thread before a DoCommand(9) (MoveAxis start) is answered, while
 * MoveAxis waits for the reply; set it before the MoveAxis. It runs mid-answer, with the driver holding its wire lock,
 * so a hook must not do wire I/O: a driver call that sends anything would wait for that lock and deadlock.
 *
 * Unpark clears `parked`, so IsParked reads false after it, as TheSkyX's does (issue #1863).
 *
 * While `fail_slew_commands` > 0, a SlewToRaDec answers a TheSkyX error and starts no slew (the count drops by one).
 * `on_slew_command`, when set, runs on the server thread before a SlewToRaDec is answered, while the driver waits
 * for the reply; set it before the slew and leave it alone while one is in flight.
 *
 * `on_position_read`, when set, runs on the server thread before every GetRaDec is answered, while the driver holds
 * its wire lock for the exchange; a case that blocks in it holds the tick that asked. Set it while no exchange is in
 * flight and leave it alone until the reads it holds are released.
 *
 * Motion safety (#2410): Abort() ends a slew in flight unless `ignore_aborts` > 0 (each Abort then drops the count
 * by one and the slew goes on); `fail_abort` answers Abort() with a TheSkyX error. `drop_slew_reply` takes a
 * SlewToRaDec and starts the slew but sends no reply; `reject_slew` answers it with a TheSkyX error and starts
 * nothing, and `reject_park` a Park. DoCommand(9) (MoveAxis start) and DoCommand(10)
 * (its stop) are counted; `fail_move_stop` answers the stop with a TheSkyX error. `ledger()` lists the motion and
 * park commands in the order they came, as "Abort", "SlewToRaDec", "MoveStart", "MoveStop" and "IsParked".
 *
 * A park in flight reads as a slew to IsSlewComplete, as TheSkyX's Park docs say to monitor it. With
 * `abort_ends_park` set, an Abort() that is not ignored also ends it (off by default: the #1838 cases let the park
 * finish after an AbortSlew). An Abort() that is not ignored ends an asynchronous FindHome (#2823).
 *
 * ConformU mode (#2697, the fake ConformU row of #2078): built from a FakeMountMotionModel::Config, the same wire
 * answers the motion commands and the reads from the shared motion model instead. A SlewToRaDec moves the position
 * over its travel time and IsSlewComplete reads 0 until it lands; ParkAndDoNotDisconnect and FindHome slew to the
 * model's park and home positions (a park or home in flight reads as a slew, IsParked reads true on arrival);
 * Sync re-labels the position; SetTracking turns tracking on and off (off, RA drifts east); DoCommand(9) runs one axis
 * at its open-loop rate until DoCommand(10); a DirectGuide MoveTelescope moves each axis by its arc seconds at
 * kGuideRateSidereal; Abort() stops every motion; GetAzAlt, Pier Side and the UTC read come from the model and its
 * clock. With `guide_holds_for_pulse` set (the fake ConformU host sets it), a DirectGuide holds its reply until the
 * move is done, as TheSkyX's synchronous MoveTelescope (lAsynchronous = 0) does; off, it answers at once. Of the
 * scripted default's knobs only mute, latency_ms and reject_connection apply in ConformU mode; the position, pier,
 * *_ms delay, fail_* and on_* knobs do not.
 *
 * KNOWN PARITY GAPS of ConformU mode (what TheSkyX does and this fake does not): no horizon or slew limits (TheSkyX
 * refuses a slew below its horizon); SetParkPosition is acknowledged and does not move the model's park position;
 * a GOTO, a park or a home runs in a straight line at one rate, with no acceleration or settle.
 *
 * Counters are atomics: the server's handler thread writes them while the
 * test thread reads.
 */
class FakeBisqueMount {
public:
    /// The scripted default the driver cases use.
    FakeBisqueMount() = default;
    /// ConformU mode: answers from a FakeMountMotionModel built from @p motion (see the class comment).
    explicit FakeBisqueMount(FakeMountMotionModel::Config motion)
        : motion_(std::make_unique<FakeMountMotionModel>(std::move(motion))) {}
    FakeBisqueMount(const FakeBisqueMount&) = delete;
    FakeBisqueMount& operator=(const FakeBisqueMount&) = delete;

    /// The motion model of a ConformU-mode mount; null for the scripted default.
    FakeMountMotionModel* motion() const { return motion_.get(); }

    /// The model setup of the fake ConformU row: the made-up Sydney Opera House site (never a real observing site),
    /// a 4 degree/s GOTO (the fake's rate, not a measured Paramount one), home on the pole counterweight down and
    /// park at hour angle -6 h on the equator, so a park and a home end in different places.
    static FakeMountMotionModel::Config conformu_motion_config() {
        FakeMountMotionModel::Config config;
        config.latitude_degrees = -33.856784;
        config.longitude_degrees = 151.215297;
        config.slew_deg_per_s = 4.0;
        config.home = {0.0, -90.0};
        config.park = {-6.0, 0.0};
        return config;
    }

    /// The DoCommand(9) open-loop rates by index, in multiples of sidereal: the nine presets of the INDI reference
    /// driver the Bisque driver follows (bisque.instructions.md).
    static constexpr double kOpenLoopRatesSidereal[] = {1.0, 2.0, 4.0, 8.0, 32.0, 64.0, 128.0, 256.0, 512.0};
    /// The rate a ConformU-mode MoveTelescope moves each axis at, in multiples of sidereal.
    static constexpr double kGuideRateSidereal = 0.5;

    /// ConformU mode: a DirectGuide holds its reply until its move ends (real time; off by default).
    std::atomic<bool> guide_holds_for_pulse{false};

    std::atomic<int> park_polls_needed{0};
    std::atomic<int> slew_polls_needed{0};
    std::atomic<int> fail_slew_polls{0};
    /// While > 0 and a park is in flight, every IsParked query answers a TheSkyX error (and the count drops by one),
    /// so the connect's IsParked never uses it up.
    std::atomic<int> fail_park_polls{0};
    /// While > 0, every IsTracking query answers a TheSkyX error (and the count drops by one).
    std::atomic<int> fail_tracking_reads{0};
    std::atomic<int> fail_slew_commands{0};
    std::function<void()> on_slew_command;
    std::function<void()> on_position_read;
    std::function<void()> on_move_start;  // server thread, mid-answer: no wire I/O in it (see above)
    std::function<void()> on_stop;        // the same, for DoCommand(10) (a MoveAxis stop)

    /// What IsTracking answers (TheSkyX reports the tracking rate; 1 is on).
    std::atomic<bool> tracking{true};

    std::atomic<bool> parked{false};
    std::atomic<bool> slewing{false};
    std::atomic<int> park_commands{0};
    std::atomic<int> unpark_commands{0};
    std::atomic<int> slew_commands{0};
    std::atomic<int> park_polls{0};
    std::atomic<int> slew_polls{0};
    std::atomic<int> slew_complete_queries{0};
    std::atomic<int> position_reads{0};
    std::atomic<int> altaz_reads{0};
    // Models the remote computer clock, not chart JD; this fake does not execute JavaScript.
    std::atomic<int64_t> utc_millis{946684800123};
    std::atomic<bool> use_computer_clock{true};
    std::atomic<int> utc_reads{0};
    std::atomic<int> transactions{0};
    std::atomic<int> latency_ms{0};
    std::atomic<int> find_home_ms{0};
    std::atomic<int> set_tracking_ms{0};
    std::atomic<int> set_tracking_commands{0};
    std::atomic<int> position_ms{0};
    std::atomic<int> is_parked_ms{0};
    std::atomic<int> slew_complete_ms{0};
    std::atomic<bool> mute{false};
    std::atomic<bool> reject_connection{false};
    std::atomic<bool> pier_west{false};
    std::atomic<double> ra_hours{5.5};
    std::atomic<double> dec_degrees{20.0};
    std::atomic<bool> land_on_target{false};
    /// With land_on_target: the slew ends this far past its target in RA (#4147).
    std::atomic<double> landing_ra_offset_hours{0.0};
    /// Added to the reported RA by every DirectGuide pulse, as a guide pulse moves the mount.
    std::atomic<double> guide_ra_step_hours{0.0};
    /// Added to the reported RA by every GetRaDec read, as a mount that keeps moving through a stop does (#2651).
    std::atomic<double> drift_ra_step_hours{0.0};
    std::atomic<int> abort_commands{0};
    std::atomic<int> ignore_aborts{0};
    std::atomic<bool> fail_abort{false};
    std::atomic<bool> drop_slew_reply{false};
    std::atomic<bool> reject_slew{false};
    std::atomic<bool> reject_park{false};
    std::atomic<int> move_starts{0};
    std::atomic<int> move_stops{0};
    std::atomic<bool> fail_move_stop{false};
    std::atomic<bool> abort_ends_park{false};

    std::vector<std::string> ledger() const {
        std::lock_guard<std::mutex> lock(ledger_mutex_);
        return ledger_;
    }
    std::atomic<int> guide_commands{0};
    std::atomic<int> guide_ms{0};
    std::atomic<int> find_home_commands{0};
    std::atomic<int> fail_find_home{0};

    std::function<std::string(const std::string&)> responder() {
        return [this](const std::string& command) { return answer(command); };
    }

private:
    static bool has(const std::string& command, const char* text) { return command.find(text) != std::string::npos; }

    void note(const char* entry) {
        std::lock_guard<std::mutex> lock(ledger_mutex_);
        ledger_.emplace_back(entry);
    }

    bool home_running() const {
        return std::chrono::steady_clock::now() - home_started_ < std::chrono::milliseconds(find_home_ms.load());
    }

    std::string answer(const std::string& command) {
        ++transactions;
        if (has(command, "ConnectAndDoNotUnpark")) return reject_connection ? "0#" : "1#";
        if (mute) return "";
        if (latency_ms.load() > 0) std::this_thread::sleep_for(std::chrono::milliseconds(latency_ms.load()));
        if (motion_) {
            if (auto reply = answer_modelled(command)) return *reply;
        }
        if (has(command, ".Abort()")) {
            ++abort_commands;
            note("Abort");
            if (fail_abort) return "|No error. Error = 1.Abort refused#";
            if (ignore_aborts.load() > 0) {
                --ignore_aborts;
            } else {
                slewing = false;
                homing_ = false;  // an asynchronous FindHome ends too (#2823)
                if (abort_ends_park) parking_ = false;
            }
            return "|No error. Error = 0.OK#";
        }
        if (has(command, "DoCommand(9,")) {
            ++move_starts;
            note("MoveStart");
            if (on_move_start) on_move_start();
            return "|No error. Error = 0.OK#";
        }
        if (has(command, "DoCommand(10,")) {
            ++move_stops;
            note("MoveStop");
            if (on_stop) on_stop();
            return fail_move_stop ? "|No error. Error = 1.stop refused#" : "|No error. Error = 0.OK#";
        }
        if (has(command, "sky6StarChart.DocumentProperty(5)") && has(command, "new Date().getTime()")) {
            ++utc_reads;
            return "|No error. Error = 0." +
                   (use_computer_clock ? std::to_string(utc_millis.load()) : std::string("unavailable")) + "#";
        }
        if (has(command, "FindHome")) {
            ++find_home_commands;
            if (fail_find_home.load() > 0) {
                --fail_find_home;
                return "|No error. Error = 0.TypeError: FindHome failed#";
            }
            // As TheSkyX: an asynchronous FindHome answers at once and IsSlewComplete answers 0 until find_home_ms of
            // real time have passed; any other (no Asynchronous = true, or an in-script IsSlewComplete loop) holds
            // the reply that long. A case can end the home at once by setting find_home_ms to 0.
            home_started_ = std::chrono::steady_clock::now();
            if (has(command, "Asynchronous = true") && !has(command, "IsSlewComplete")) {
                homing_ = true;
            } else {
                while (home_running()) std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            return "|No error. Error = 0.OK#";
        }
        if (has(command, "SetTracking")) {
            ++set_tracking_commands;
            if (set_tracking_ms.load() > 0) {
                std::this_thread::sleep_for(std::chrono::milliseconds(set_tracking_ms.load()));
            }
        }
        if (has(command, "GetRaDec")) {
            if (on_position_read) on_position_read();
            if (position_ms.load() > 0) std::this_thread::sleep_for(std::chrono::milliseconds(position_ms.load()));
            ++position_reads;
            if (drift_ra_step_hours.load() != 0.0) ra_hours = ra_hours.load() + drift_ra_step_hours.load();
            return "|No error. Error = 0." + std::to_string(ra_hours.load()) + "," +
                   std::to_string(dec_degrees.load()) + "#";
        }
        if (has(command, "Pier Side")) return pier_west ? "|No error. Error = 0.1#" : "|No error. Error = 0.0#";
        if (has(command, "GetAzAlt")) {
            ++altaz_reads;
            return "|No error. Error = 0.100.0,45.0#";
        }
        if (has(command, "ParkAndDoNotDisconnect")) {
            ++park_commands;
            if (reject_park) return "|No error. Error = 1.Park refused#";
            park_polls = 0;
            parking_ = true;
            return "|No error. Error = 0.OK#";
        }
        if (has(command, "IsParked")) {
            note("IsParked");
            if (is_parked_ms.load() > 0) std::this_thread::sleep_for(std::chrono::milliseconds(is_parked_ms.load()));
            if (parking_ && fail_park_polls.load() > 0) {
                --fail_park_polls;
                return "|No error. Error = 1.IsParked unavailable#";
            }
            if (parking_ && ++park_polls > park_polls_needed.load()) {
                parking_ = false;
                parked = true;
            }
            return parked ? "|No error. Error = 0.true#" : "|No error. Error = 0.false#";
        }
        if (has(command, "sky6RASCOMTele.Unpark()")) {
            ++unpark_commands;
            parked = false;
            return "|No error. Error = 0.OK#";
        }
        if (has(command, "Sync(")) {
            double ra = 0.0, dec = 0.0;
            if (std::sscanf(command.c_str() + command.find("Sync("), "Sync(%lf, %lf", &ra, &dec) == 2) {
                ra_hours = ra;
                dec_degrees = dec;
            }
            return "|No error. Error = 0.OK#";
        }
        if (has(command, "SlewToRaDec")) {
            ++slew_commands;
            note("SlewToRaDec");
            if (reject_slew) return "|No error. Error = 1.Slew refused#";
            if (on_slew_command) on_slew_command();
            if (fail_slew_commands.load() > 0) {
                --fail_slew_commands;
                return "|No error. Error = 0.TypeError: SlewToRaDec refused#";
            }
            std::sscanf(command.c_str() + command.find("SlewToRaDec("), "SlewToRaDec(%lf, %lf", &target_ra_,
                        &target_dec_);
            slew_polls = 0;
            slewing = true;
            if (drop_slew_reply) return "";
            return "|No error. Error = 0.OK#";
        }
        if (has(command, "IsSlewComplete")) {
            ++slew_complete_queries;
            if (slew_complete_ms.load() > 0) {
                std::this_thread::sleep_for(std::chrono::milliseconds(slew_complete_ms.load()));
            }
            if (homing_ && home_running()) {
                return "|No error. Error = 0.0#";
            }
            homing_ = false;
            if (fail_slew_polls.load() > 0) {
                --fail_slew_polls;
                return "|No error. Error = 1.IsSlewComplete unavailable#";
            }
            if (slewing && ++slew_polls > slew_polls_needed.load()) {
                slewing = false;
                if (land_on_target) {
                    ra_hours = target_ra_ + landing_ra_offset_hours.load();
                    dec_degrees = target_dec_;
                }
            }
            return slewing || parking_ ? "|No error. Error = 0.0#" : "|No error. Error = 0.1#";
        }
        if (has(command, "DirectGuide")) {
            ++guide_commands;
            if (guide_ms.load() > 0) std::this_thread::sleep_for(std::chrono::milliseconds(guide_ms.load()));
            ra_hours = ra_hours.load() + guide_ra_step_hours.load();
            return "|No error. Error = 0.OK#";
        }
        if (has(command, "IsTracking") && fail_tracking_reads.load() > 0) {
            --fail_tracking_reads;
            return "|No error. Error = 1.IsTracking unavailable#";
        }
        if (has(command, "IsTracking")) return tracking ? "|No error. Error = 0.1#" : "|No error. Error = 0.0#";
        return "|No error. Error = 0.OK#";
    }

    // ---- ConformU mode: the commands the motion model answers (#2697) ----

    static std::string ok_reply(const std::string& value) { return "|No error. Error = 0." + value + "#"; }

    // The arguments of `name(a, b` in @p command; false when they do not parse.
    static bool args_of(const std::string& command, const char* name, double& a, double& b) {
        const auto at = command.find(name);
        if (at == std::string::npos) return false;
        const std::string format = std::string(name) + "%lf, %lf";
        return std::sscanf(command.c_str() + at, format.c_str(), &a, &b) == 2;
    }

    static std::string pair_reply(double a, double b) {
        char text[96];
        std::snprintf(text, sizeof(text), "%.9f,%.9f", a, b);
        return ok_reply(text);
    }

    // DirectGuide MoveTelescope(dRa, dDec): each axis moves its arc seconds (RA in arc seconds of RA angle, east
    // positive; Dec north positive) at kGuideRateSidereal. Returns how long the longer move runs.
    std::chrono::milliseconds modelled_guide(double ra_arcsec, double dec_arcsec) {
        using Axis = FakeMountMotionModel::Axis;
        const double speed = kGuideRateSidereal * FakeMountMotionModel::kSiderealDegPerSec;
        std::chrono::milliseconds longest{0};
        const auto move = [&](Axis axis, double arcsec) {
            if (arcsec == 0.0) return;
            const double seconds = std::fabs(arcsec) / 3600.0 / speed;
            const auto run = std::chrono::milliseconds(std::llround(seconds * 1000.0));
            motion_->pulse(axis, arcsec > 0.0 ? speed : -speed, run);
            longest = std::max(longest, run);
        };
        move(Axis::Ra, ra_arcsec);
        move(Axis::Dec, dec_arcsec);
        return longest;
    }

    // nullopt: the command is answered by the scripted branches below (the handshake, SetParkPosition, the rest).
    std::optional<std::string> answer_modelled(const std::string& command) {
        using Axis = FakeMountMotionModel::Axis;
        const std::string ok = ok_reply("OK");
        if (has(command, ".Abort()")) {
            ++abort_commands;
            note("Abort");
            motion_->stop();
            return ok;
        }
        if (has(command, "DoCommand(9,")) {
            ++move_starts;
            note("MoveStart");
            int direction = -1;
            int rate = -1;
            constexpr int kRates = static_cast<int>(std::size(kOpenLoopRatesSidereal));
            const char* args = command.c_str() + command.find("DoCommand(9,");
            if (std::sscanf(args, "DoCommand(9,'%d|%d'", &direction, &rate) != 2 || direction < 0 || direction > 3 ||
                rate < 0 || rate >= kRates) {
                return ok_reply("TypeError: DoCommand(9) arguments are invalid");
            }
            // 0 North, 1 South (Dec), 2 East, 3 West (RA): sky directions, so east raises RA and north raises Dec.
            const double deg_per_s = kOpenLoopRatesSidereal[rate] * FakeMountMotionModel::kSiderealDegPerSec;
            motion_->move_axis(direction < 2 ? Axis::Dec : Axis::Ra,
                               (direction == 0 || direction == 2) ? deg_per_s : -deg_per_s);
            return ok;
        }
        if (has(command, "DoCommand(10,")) {  // stops the open-loop motion on both axes, not a GOTO
            ++move_stops;
            note("MoveStop");
            motion_->move_axis(Axis::Ra, 0.0);
            motion_->move_axis(Axis::Dec, 0.0);
            return ok;
        }
        if (has(command, "sky6StarChart.DocumentProperty(5)") && has(command, "new Date().getTime()")) {
            ++utc_reads;
            const auto millis =
                std::chrono::duration_cast<std::chrono::milliseconds>(motion_->now().time_since_epoch()).count();
            return ok_reply(std::to_string(millis));
        }
        if (has(command, "FindHome")) {
            ++find_home_commands;
            motion_->go_home();
            return ok;
        }
        if (has(command, "GetRaDec")) {
            ++position_reads;
            const auto state = motion_->state();
            return pair_reply(state.ra_hours, state.dec_degrees);
        }
        if (has(command, "Pier Side")) return ok_reply(motion_->pier_side() == 1 ? "1" : "0");
        if (has(command, "GetAzAlt")) {
            ++altaz_reads;
            return pair_reply(motion_->azimuth_degrees(), motion_->altitude_degrees());
        }
        if (has(command, "ParkAndDoNotDisconnect")) {
            ++park_commands;
            motion_->park();
            return ok;
        }
        if (has(command, "IsParked")) {
            note("IsParked");
            return ok_reply(motion_->parked() ? "true" : "false");
        }
        if (has(command, "sky6RASCOMTele.Unpark()")) {
            ++unpark_commands;
            motion_->unpark();
            return ok;
        }
        double a = 0.0;
        double b = 0.0;
        if (has(command, "Sync(")) {
            if (!args_of(command, "Sync(", a, b)) return ok_reply("TypeError: Sync arguments are invalid");
            motion_->set_position(a, b);
            return ok;
        }
        if (has(command, "SlewToRaDec")) {
            ++slew_commands;
            note("SlewToRaDec");
            if (!args_of(command, "SlewToRaDec(", a, b))
                return ok_reply("TypeError: SlewToRaDec arguments are invalid");
            (void)motion_->goto_radec(a, b);
            return ok;
        }
        if (has(command, "IsSlewComplete")) {  // a park or a home in flight reads as a slew
            ++slew_complete_queries;
            return ok_reply(motion_->slewing() ? "0" : "1");
        }
        if (has(command, "DirectGuide")) {
            ++guide_commands;
            if (!args_of(command, "MoveTelescope(", a, b)) {
                return ok_reply("TypeError: MoveTelescope arguments are invalid");
            }
            const auto run = modelled_guide(a, b);
            if (guide_holds_for_pulse) std::this_thread::sleep_for(run);
            return ok;
        }
        if (has(command, "SetTracking(")) {
            int on = 0;
            if (std::sscanf(command.c_str() + command.find("SetTracking("), "SetTracking(%d", &on) != 1) {
                return ok_reply("TypeError: SetTracking arguments are invalid");
            }
            motion_->set_tracking(on != 0);
            return ok;
        }
        if (has(command, "IsTracking")) return ok_reply(motion_->tracking() ? "1" : "0");
        return std::nullopt;
    }

    std::unique_ptr<FakeMountMotionModel> motion_;  // ConformU mode only
    std::atomic<bool> parking_{false};
    mutable std::mutex ledger_mutex_;
    std::vector<std::string> ledger_;                       // under ledger_mutex_
    std::chrono::steady_clock::time_point home_started_{};  // handler thread only, with homing_
    bool homing_ = false;
    double target_ra_ = 0.0;  // written and read on the server's handler thread only
    double target_dec_ = 0.0;
};

}  // namespace alpacacore::test
