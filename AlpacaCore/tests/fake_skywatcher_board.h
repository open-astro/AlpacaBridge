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
// The transport-free Sky-Watcher motor controller simulator: the profile, the
// continuous axis model (counts advance with the clock per the commanded
// mode/rate, gotos ramp to their target and stop, the home-index registers
// latch when an axis sweeps past the simulated sensor), the failure and motion
// knobs and the ":" command handler. FakeSkyWatcherMount (loopback UDP) and
// FakeSkyWatcherSerialBoard (pty) are the transports over it; handle() takes one frame and returns the reply without
// the trailing CR. Moved out of fake_skywatcher_mount.h with no logic change (open-astro#604, slice A).
//
// The clock is injected (open-astro#715, decision 0005): by default the real
// one, so motion runs in real time; a test that passes a FakeTaskClock moves
// the axes only through advance(), so a 180 degree flip lands in the same
// real instant. frames_seen() / wait_for_frames() block until the driver has
// sent its next frame, so a case never sleeps for a driver timer.
//
// Simulated geometry matches the Wave 100i values captured in
// .github/instructions/skywatcher.instructions.md:
// CPR 4147200, timer 14 MHz, high-speed ratio 1, firmware reply "=033A44",
// feature register 0x100C (home indexers present on both axes).

#include <alpacacore/util/task_clock.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#ifndef FAKE_CONFORMU_SKYWATCHER
#include "driver_rig.h"
#endif

namespace alpacacore::test {

// A simulated board's identity and geometry. The presets are REAL hardware
// captures, so the loopback tests exercise the same numbers the driver sees on
// the bench rather than idealised ones.
struct FakeMountProfile {
    uint32_t cpr = 4147200;
    // Dec-axis counts per revolution when the board reports a different ":a2"
    // from its ":a1"; 0 means "same as cpr", which is every board here but the
    // EQ-AL55i Pro. Kept opt-in so the existing profiles are untouched.
    uint32_t cpr_dec = 0;
    uint32_t timer_freq = 14000000;
    // ":D" (sidereal step period). 0 derives it from timer_freq and the axis CPR.
    uint32_t sidereal_period = 0;
    std::string version_reply = "033A44";  // ":e" payload: fw 3.58, mount code 0x44
    std::string high_speed_ratio_reply = "01";
    uint32_t features = 0x100C;  // ":q" 0x000001: POLAR_LED | IS_AZEQ | HOME_INDEXER
    // ":s" (steps per worm). nullopt: the board rejects ":s" with "!0".
    // A value, zero included, is answered as "=" + that value.
    std::optional<uint32_t> steps_per_worm;
    // ":i" (read the step period) answers "=FFFFFF" whatever ":I" stored,
    // instead of the stored preset. Off for every board that has been seen
    // to read its preset back.
    bool step_period_readback_all_ones = false;
    // Axis acceleration in counts/s^2. 0 (every capture but the rig's) keeps the instant model: a goto runs at
    // kGotoDegPerSec from its first count, a speed start jumps to its rate, ":L" stops at once and ":K" runs on for
    // set_stop_ramp_ms(). Non-zero, every start, goto landing and stop ramps at this rate instead (see Axis::advance).
    double accel_counts_per_s2 = 0.0;
    // With acceleration: ":L" ramps down like ":K" instead of stopping at once.
    bool instant_stop_ramps = false;
    // With acceleration: ":f" keeps reading running this long after the axis has come to rest.
    int settle_ms = 0;

    // Wave 100i, MC firmware 3.58, mount code 0x44 (.github/instructions/skywatcher.instructions.md capture).
    static FakeMountProfile wave_100i() { return FakeMountProfile{}; }

    // Sky-Watcher EQM-35 Pro, MC firmware 3.39, mount code 0x32. Captured over
    // the mount's built-in USB port (onboard PL2303 @ 115200) on 2026-09-06:
    //   :e -> =032732   :a -> 9216000   :b -> 16000000   :g -> 01
    //   :s -> 68266 (9216000/68266 = 135 worm teeth)
    //   :q 0x000001 -> 0x7000  POLAR_LED | COMMON_SLEW_START | HALF_CURRENT_TRACKING
    // No HOME_INDEXER bit (0x04) -> find_home() takes the count-frame fallback
    // instead of AutoHome; get_can_find_home() stays true unconditionally.
    static FakeMountProfile eqm35_pro() {
        FakeMountProfile p;
        p.cpr = 9216000;
        p.timer_freq = 16000000;
        p.sidereal_period = 149592;  // the EQM-35 Pro capture
        p.version_reply = "032732";
        p.high_speed_ratio_reply = "01";
        p.features = 0x7000;
        p.steps_per_worm = 68266;
        return p;
    }

    // Sky-Watcher EQ-AL55i Pro, MC firmware 3.46, mount code 0x09. Read from
    // the board by its owner on 2026-09-20 (open-astro#306) over the mount's
    // own USB port, an STM32 CDC-ACM port like the Wave's, not a PL2303:
    //   :e -> =032E09   :a1 -> 4032000   :a2 -> 3600000   :b -> 16000000
    //   :g -> 01        :q 0x000001 -> 0x9000
    // The two axes report DIFFERENT counts per revolution, the only board here
    // that does.
    //   :s1 -> =000000  :s2 -> =000000   (2026-09-22, open-astro#306, read twice
    //   per axis through CommandString Raw=true, mount stationary at home)
    // That is a real zero reply, not the "!0" the Wave gives. Whether this
    // firmware leaves the register unpopulated or 0x09 does not count worm
    // steps the same way is not known from one reading.
    // ":g" is recorded as read: the reporter could not confirm that 0x01 is
    // what this firmware is expected to return. It is inert either way -- the
    // driver already reads a high-speed ratio of 0 as 1.
    // No HOME_INDEXER bit (0x04) -> find_home() takes the count-frame fallback
    // instead of AutoHome; get_can_find_home() stays true unconditionally.
    // ":i1"/":i2" -> =FFFFFF on every read, whatever ":I" wrote, while ":j"
    // showed the axis running at the written rate (same mount on MC 3.48,
    // TRACE log 2026-09-26, open-astro#686).
    // The hardware rig's board (open-astro AlpacaBridge Raspberry Pi 5 rig, EQMOD cable at 115200), read and moved
    // directly with the service stopped on 2026-11-29:
    //   :e -> =032F32 (MC 3.47, mount code 0x32)   :a -> 9216000   :b -> 16000000   :g -> 01
    //   :s -> 68266   :D -> 149590   :q 0x000001 -> 0x6000   :i -> 000000 before any ":I"
    //   unknown command ":Z1" -> !0; ":j3" answers axis 1's count; every reply in 1-2 ms.
    // Motion, both axes alike: a 2 degree fast goto is a triangle at 47,100 counts/s^2 (positions follow
    // 0.5 a t^2 to within one poll; peak 48,900 counts/s at the midpoint, landing exact, ":f" running for ~80 ms
    // after the last count); a 1 deg/s speed start ramps at the same rate; ":K" and ":L" alike coast 6,991 counts
    // (v^2 / 2a) and clear running after ~615 ms. The top goto speed was not reached by a 2 degree goto, so the fake
    // keeps kGotoDegPerSec as the cap.
    static FakeMountProfile rig_mc347() {
        FakeMountProfile p = eqm35_pro();
        p.version_reply = "032F32";
        p.features = 0x6000;
        p.accel_counts_per_s2 = 47100.0;
        p.instant_stop_ramps = true;
        p.settle_ms = 75;
        return p;
    }
    static FakeMountProfile eq_al55i() {
        FakeMountProfile p;
        p.cpr = 4032000;
        p.cpr_dec = 3600000;
        p.timer_freq = 16000000;
        p.version_reply = "032E09";
        p.high_speed_ratio_reply = "01";
        p.features = 0x9000;
        p.steps_per_worm = 0;
        p.step_period_readback_all_ones = true;
        return p;
    }
};

class FakeSkyWatcherBoard {
#ifndef FAKE_CONFORMU_SKYWATCHER
    // A missing unlock or a dropped clock wait can strand a driver call or its teardown (#3673).
    // Bound each board lifetime across both transports. The slowest clean case took 44 s on arm64.
    CaseWatchdog watchdog_{std::chrono::minutes(4)};
#endif

public:
    static constexpr uint32_t kHome = 0x800000;
    static constexpr double kSiderealDegPerSec = 360.0 / 86164.0905;
    static constexpr double kGotoDegPerSec = 800.0 * kSiderealDegPerSec;

    const uint32_t kCpr;
    const uint32_t kCprDec;
    const uint32_t kTimerFreq;

    /// @param clock the clock the axis model integrates motion against.
    /// Real by default; a FakeTaskClock makes motion virtual (see the file
    /// comment). The clock must outlive the board.
    explicit FakeSkyWatcherBoard(FakeMountProfile profile = FakeMountProfile::wave_100i(),
                                 alpacacore::util::TaskClock& clock = alpacacore::util::default_task_clock())
        : kCpr(profile.cpr),
          kCprDec(profile.cpr_dec != 0 ? profile.cpr_dec : profile.cpr),
          kTimerFreq(profile.timer_freq),
          profile_(std::move(profile)),
          clock_(clock) {
        axes_[0].cpr = kCpr;
        axes_[1].cpr = kCprDec;
        for (Axis& a : axes_) {
            a.accel = profile_.accel_counts_per_s2;
            a.settle = std::chrono::milliseconds(profile_.settle_ms);
        }
        axes_[0].last = now();
        axes_[1].last = now();
    }

    FakeSkyWatcherBoard(const FakeSkyWatcherBoard&) = delete;
    FakeSkyWatcherBoard& operator=(const FakeSkyWatcherBoard&) = delete;

    const FakeMountProfile& profile() const { return profile_; }

    /// PHYSICAL axis angle in degrees — survives ":E" count re-stamps (the
    /// frame shift is tracked), so tests can assert where the axis really is.
    double physical_degrees(int axis) {
        std::lock_guard<std::mutex> lock(mutex_);
        Axis& a = ax(axis);
        a.advance(now());
        return (static_cast<double>(a.counts + a.frame_shift) - static_cast<double>(kHome)) * 360.0 / a.cpr;
    }

    /// open-astro#437: give @p axis a gear gap of @p counts between the motor
    /// and the output shaft (0, the default, couples them rigidly). After a
    /// reversal the shaft stays put until the motor has travelled the gap:
    /// the shaft sits at the motor's count when the motor last moved down,
    /// and @p counts below it when the motor last moved up. The shaft starts
    /// at the motor's count.
    void set_gear_gap(int axis, int64_t counts) {
        std::lock_guard<std::mutex> lock(mutex_);
        Axis& a = ax(axis);
        a.advance(now());
        a.gear_gap = counts;
        a.shaft = a.counts + a.frame_shift;
    }

    /// open-astro#437: the output shaft's angle in degrees, in the
    /// controller's count frame: what the register would read if it measured
    /// the shaft instead of the motor. Equals axis_degrees() with no gear gap.
    double shaft_degrees(int axis) {
        std::lock_guard<std::mutex> lock(mutex_);
        Axis& a = ax(axis);
        a.advance(now());
        return (static_cast<double>(a.shaft - a.frame_shift) - static_cast<double>(kHome)) * 360.0 / a.cpr;
    }

    /// Signed axis angle in degrees from COUNT home (the controller's frame).
    double axis_degrees(int axis) {
        std::lock_guard<std::mutex> lock(mutex_);
        Axis& a = ax(axis);
        a.advance(now());
        return (static_cast<double>(a.counts) - static_cast<double>(kHome)) * 360.0 / a.cpr;
    }

    /// Number of ":J" start commands received for an axis (regression: no
    /// motor start may reach the controller after an AbortSlew returns).
    int start_count(int axis) {
        std::lock_guard<std::mutex> lock(mutex_);
        return ax(axis).start_count;
    }

    /// Number of ":K"/":L" stop commands received for an axis (regression:
    /// a superseded goto dispatch must still stop BOTH axes).
    int stop_count(int axis) {
        std::lock_guard<std::mutex> lock(mutex_);
        return ax(axis).stop_count;
    }

    /// Number of ":i" step-period inquiries received for an axis
    /// (open-astro#686: a board whose ":i" is meaningless must not be asked).
    int step_period_inquiry_count(int axis) {
        std::lock_guard<std::mutex> lock(mutex_);
        return ax(axis).step_period_inquiries;
    }

    // The direction latched by the last ":G" on the axis ('0' or '1').
    char axis_dir(int axis) {
        std::lock_guard<std::mutex> lock(mutex_);
        return ax(axis).dir;
    }

    bool axis_running(int axis) {
        std::lock_guard<std::mutex> lock(mutex_);
        Axis& a = ax(axis);
        a.advance(now());
        return a.running;
    }

    /// The axis is running a GOTO (":G" goto mode + ":J", not yet at its
    /// target): the state a fake-clock test jumps virtual time through.
    bool axis_in_goto(int axis) {
        std::lock_guard<std::mutex> lock(mutex_);
        Axis& a = ax(axis);
        a.advance(now());
        return a.running && a.in_goto;
    }

    /// Number of well-formed frames handled so far, for one command letter
    /// (':f' status inquiries as 'f', ':J' starts as 'J', ...) or, with
    /// @p cmd 0, for every command.
    int frames_seen(char cmd = 0) {
        std::lock_guard<std::mutex> lock(mutex_);
        return frame_count(cmd);
    }

    /// Every motion-shaping frame (":G" ":S" ":I" ":J" ":K" ":L" ":E"), in the
    /// order the board received it and exactly as framed, status polls left
    /// out: the command stream a byte-identical case compares.
    std::vector<std::string> motion_log() {
        std::lock_guard<std::mutex> lock(mutex_);
        return motion_log_;
    }

    /// Forget the motion log so far (a case that wants only the stream of one move).
    void clear_motion_log() {
        std::lock_guard<std::mutex> lock(mutex_);
        motion_log_.clear();
    }

    /// Blocks until frames_seen(cmd) >= @p n or @p real_timeout of real time
    /// passes; returns whether @p n was reached. The rendezvous with the
    /// driver's board traffic: a test that must wait for the driver's next
    /// poll waits for its frame instead of sleeping for its timer.
    bool wait_for_frames(char cmd, int n, std::chrono::milliseconds real_timeout) {
        std::unique_lock<std::mutex> lock(mutex_);
        return frames_cv_.wait_for(lock, real_timeout, [this, cmd, n] { return frame_count(cmd) >= n; });
    }

    /// Place the simulated home-index sensor (axis degrees from count home).
    void set_home_index_degrees(int axis, double deg) {
        std::lock_guard<std::mutex> lock(mutex_);
        Axis& a = ax(axis);
        a.home_index_counts =
            static_cast<int64_t>(kHome) - a.frame_shift + static_cast<int64_t>(std::llround(deg * a.cpr / 360.0));
    }

    /// While @p on, ":f" reports @p axis running whatever its motion (the
    /// physical axis is untouched): a board that never reports a goto landed,
    /// or an axis that never reports at rest. The driver's slew-complete,
    /// homing and stop-confirm deadlines are what end the wait.
    void hold_running(int axis, bool on) {
        std::lock_guard<std::mutex> lock(mutex_);
        ax(axis).hold_running = on;
    }

    /// While @p on, ":f" reports @p axis NOT running whatever its motion: a
    /// board whose goto start the driver never sees, which only the
    /// slew-complete wait's start grace covers.
    void hide_running(int axis, bool on) {
        std::lock_guard<std::mutex> lock(mutex_);
        ax(axis).hide_running = on;
    }

    /// Simulate deceleration: ":K" keeps the axis running (at its current
    /// rate) for this long before it reports stopped — the window in which
    /// the driver's stop-waits poll (issue #212 coverage).
    void set_stop_ramp_ms(int ms) {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_ramp_ms_ = ms;
    }

    /// While @p on, answer every ":e" identity request with a reply of the
    /// right length that is not hex, so the driver's identify fails
    /// (open-astro#458 review: an unidentified board loses its measured
    /// dec-axis sense). Every one, not a count: the UDP link check sends its
    /// own ":e1" first and accepts any OK-shaped reply.
    void set_garbled_version_replies(bool on) {
        std::lock_guard<std::mutex> lock(mutex_);
        garbled_version_replies_ = on;
    }

    /// Acknowledge but silently DROP the next @p n ":I" step-period writes on
    /// an axis (regression: the ":i" readback logs the mismatch but the write
    /// is NOT resent and the call does NOT throw -- the INDI/EQMod contract).
    void drop_step_period_writes(int axis, int n) {
        std::lock_guard<std::mutex> lock(mutex_);
        ax(axis).drop_step_period_writes = n;
    }

    /// Acknowledge and STORE (":i" will read it back correctly) the next @p n
    /// ":I" writes to a RUNNING axis, but do NOT apply them to the spinning
    /// motor until a fresh ":J" arrives. Models the EQM-35 Pro ConformU
    /// failure (2026-09-06): a live step-period change during PulseGuide
    /// East whose ":i" readback matched what was written, yet the axis held
    /// its old rate for the whole pulse. Root cause on the real board is
    /// unconfirmed (~22% of live East/West pulses, never in isolation); this
    /// models the failure shape closely enough to prove the ":J" re-kick works.
    void stall_live_rate_writes(int axis, int n) {
        std::lock_guard<std::mutex> lock(mutex_);
        ax(axis).stall_live_rate_writes = n;
    }

    /// Swallow the re-latch of the next @p n ":J" on a RUNNING axis: the kick
    /// is acknowledged but the stored preset still is not applied. Combined
    /// with stall_live_rate_writes this is a stall that survives the driver's
    /// ":I"+":J" and can only be recovered by the sampled rate-applied check
    /// re-kicking (verify_live_rate_or_rekick). On a board that skips the
    /// live-rate re-latch (EQ-AL55i Pro, 0x09, #666) there is no dispatch ":J"
    /// to swallow, so only the verify resend's ":J" is affected.
    void ignore_start_relatches(int axis, int n) {
        std::lock_guard<std::mutex> lock(mutex_);
        ax(axis).ignore_start_relatches = n;
    }

    /// Latch the next @p n ":J" starts that arrive on a STOPPED, non-goto axis
    /// -- the tracking restart after a slew landing -- at @p factor times the
    /// commanded rate. Models the #432 symptom directly: the board accepts the
    /// restart, ":i" reads back exactly what the driver wrote, and the axis
    /// nonetheless runs at the wrong rate, so only a sampled position check
    /// can see it.
    ///
    /// A dropped ":I" cannot produce this: dispatch_goto_locked() writes only
    /// ":G"/":S"/":J", never ":I", so the axis still holds the tracking period
    /// from before the slew and the restart's ":J" re-latches it CORRECTLY.
    void restart_tracking_at_wrong_rate(int axis, int n, double factor = 2.0) {
        std::lock_guard<std::mutex> lock(mutex_);
        ax(axis).wrong_restart_latches = n;
        ax(axis).wrong_restart_factor = factor;
    }

    /// Report the next @p n goto landings as STOPPED while the axis is still
    /// @p deg short of its goto target, then creep that remainder in over
    /// @p coast_ms. Models the real landing the #432 session measured: ":f"
    /// clears its running bit when the controller ends its braking ramp, but
    /// the last counts keep arriving, so a position read taken the instant
    /// the slew "completes" is short of where the axis actually settles.
    ///
    /// This is the seam wait_axis_stationary_locked() exists for, and the one
    /// stop_ramp_ms_ cannot provide: a ramped ":K" keeps ":f" RUNNING for the
    /// whole ramp, so the driver's ordinary stop-wait already covers it and
    /// the stationary check has no window left to close.
    void land_short_by(int axis, int n, double deg, int coast_ms) {
        std::lock_guard<std::mutex> lock(mutex_);
        Axis& a = ax(axis);
        a.short_landings = n;
        a.short_counts = static_cast<int64_t>(std::llround(deg * a.cpr / 360.0));
        a.coast_ms = coast_ms;
    }

    /// open-astro#437: motion frames (":G" ":S" ":I" ":J" ":K" ":L" ":E") the
    /// axis received while still coasting in after a land_short_by() landing,
    /// the window the driver's landing settle exists for. A ":K" counts too: it
    /// ends the coast here, so a motion start that stops the axis first would
    /// otherwise reach its ":J" with nothing left to see.
    int commands_while_coasting(int axis) {
        std::lock_guard<std::mutex> lock(mutex_);
        return ax(axis).commands_while_coasting;
    }

    /// open-astro#437: answer the next @p n ":f" inquiries on an axis with
    /// "!0", so the wrapper throws: a status read that fails. With
    /// @p after_next_start the count starts at the axis' next ":J".
    void fail_status_replies(int axis, int n, bool after_next_start = false) {
        std::lock_guard<std::mutex> lock(mutex_);
        (after_next_start ? ax(axis).failed_status_replies_on_start : ax(axis).failed_status_replies) = n;
    }

    /// open-astro#437: answer the first ":f" after the axis' next ":J" as
    /// STOPPED although the axis runs: a board that has not latched the start
    /// yet. The slew wait must not take it for the end of the leg.
    void report_stopped_after_next_start(int axis) {
        std::lock_guard<std::mutex> lock(mutex_);
        ax(axis).stopped_reply_on_start = true;
    }

    /// How many of those failed replies are still to be served.
    int status_failures_pending(int axis) {
        std::lock_guard<std::mutex> lock(mutex_);
        return ax(axis).failed_status_replies + ax(axis).failed_status_replies_on_start;
    }

    /// Refuse the next @p n ":J" on an axis with "!2" (Motor not stopped):
    /// the start/re-latch throws in the wrapper. Models a transport-level
    /// failure of the ":J" kick that follows a live ":I" (#249 review).
    void reject_start_motion(int axis, int n) {
        std::lock_guard<std::mutex> lock(mutex_);
        ax(axis).reject_starts = n;
    }

    /// open-astro#4009: answer the next @p n ":J" on @p axis with "!4" (not initialized) and run the axis anyway, as
    /// an EQM-35 Pro did after a mains cut.
    void reject_but_start(int axis, int n) {
        std::lock_guard<std::mutex> lock(mutex_);
        ax(axis).reject_but_start = n;
    }

    /// Refuse the next @p n instant-stop command on an axis. Used to verify
    /// that async-operation cleanup preserves stop failures.
    void reject_instant_stop(int axis, int n) {
        std::lock_guard<std::mutex> lock(mutex_);
        ax(axis).reject_instant_stops = n;
    }

    /// open-astro#2407: ack the next @p n instant stops (":L") on an axis and keep running, as a board that lost
    /// the command after its reply would. stop_count() still counts them.
    void ignore_instant_stops(int axis, int n) {
        std::lock_guard<std::mutex> lock(mutex_);
        ax(axis).ignore_instant_stops = n;
    }

    /// Ack the next @p n ramped stops (":K") on an axis and keep running, as ignore_instant_stops() does for ":L".
    void ignore_ramped_stops(int axis, int n) {
        std::lock_guard<std::mutex> lock(mutex_);
        ax(axis).ignore_ramped_stops = n;
    }

    /// open-astro#2407: refuse the next @p n ramped stops (":K") on an axis with "!2", as the disconnect's
    /// best-effort stop sees on a board that will not take it. Nothing is applied.
    void reject_ramped_stops(int axis, int n) {
        std::lock_guard<std::mutex> lock(mutex_);
        ax(axis).reject_ramped_stops = n;
    }

    /// Answer the next @p times frames of @p cmd, on either axis, with @p reply verbatim ("!3", "=", "=GG1") and apply
    /// nothing: a refusal code or a malformed answer the axis model never gives. The frame is still counted. With
    /// @p skip, the @p skip frames of @p cmd before them are answered as usual.
    void answer_next(char cmd, std::string reply, int times = 1, int skip = 0) {
        std::lock_guard<std::mutex> lock(mutex_);
        scripted_reply_[static_cast<unsigned char>(cmd)] = std::move(reply);
        scripted_left_[static_cast<unsigned char>(cmd)] = times;
        scripted_skip_[static_cast<unsigned char>(cmd)] = skip;
    }

    /// The T1 step period the axis is actually running with (last APPLIED ":I").
    uint32_t step_period(int axis) {
        std::lock_guard<std::mutex> lock(mutex_);
        return static_cast<uint32_t>(ax(axis).t1);
    }

    /// Position counts ":j" reports for @p axis (24 bit), set without any
    /// motion: a test's way to put the axis somewhere. Unlike
    /// jump_axis_degrees() it takes the raw register value, so a case can
    /// place the axis at any count.
    void set_counts(int axis, uint32_t counts) {
        std::lock_guard<std::mutex> lock(mutex_);
        Axis& a = ax(axis);
        a.advance(now());
        a.counts = counts & 0xFFFFFF;
        a.shaft = a.counts + a.frame_shift;
    }

    /// open-astro#521: put @p axis in the running state with no motion, as a
    /// board whose motion outlived the driver's link is. @p speed_mode true
    /// models a MoveAxis or tracking drive (the case the driver classifies as
    /// NOT slewing), false a GOTO that ":f" reports as one. The axis holds its
    /// count until a ":G"/":I"/":J" gives it a motion (a goto is not driven
    /// to a target here); ":K"/":L" clear it.
    void set_axis_running(int axis, bool running, bool speed_mode = true) {
        std::lock_guard<std::mutex> lock(mutex_);
        Axis& a = ax(axis);
        a.advance(now());
        a.running = running;
        a.speed_mode = speed_mode;
        a.in_goto = false;
        a.rate_counts = 0.0;
        a.stopping = false;
    }

    /// The mode the last ":G" (or set_axis_running()) selected for @p axis:
    /// true = speed mode (a MoveAxis or tracking drive), false = GOTO.
    bool axis_speed_mode(int axis) {
        std::lock_guard<std::mutex> lock(mutex_);
        return ax(axis).speed_mode;
    }

    /// open-astro#505: the ":F" initialization bit on both axes. A board that
    /// power-cycles mid-session comes back with this false while answering
    /// every frame normally.
    void set_init_done(bool init_done) {
        std::lock_guard<std::mutex> lock(mutex_);
        axes_[0].init_done = init_done;
        axes_[1].init_done = init_done;
    }

    /// Move the simulated axes instantly (test setup).
    void jump_axis_degrees(int axis, double deg) {
        std::lock_guard<std::mutex> lock(mutex_);
        Axis& a = ax(axis);
        a.advance(now());
        const int64_t moved =
            static_cast<int64_t>(kHome) + static_cast<int64_t>(std::llround(deg * a.cpr / 360.0)) - a.counts;
        a.counts += moved;
        a.shaft += moved;  // a set-up jump carries the shaft along, gap unchanged
    }

protected:
    struct Axis {
        // Copy of the profile CPR: the goto ramp below needs it, and a nested
        // type cannot reach the enclosing object's non-static members.
        uint32_t cpr = 4147200;
        int64_t counts = kHome;
        double rate_counts = 0.0;  // signed counts/sec while running
        double count_frac = 0.0;   // sub-count remainder carried between advance() calls
        double accel = 0.0;        // counts/s^2 from the profile; 0 = the instant model
        std::chrono::milliseconds settle{0};
        double vel = 0.0;                                                   // signed counts/s (acceleration model)
        double exact = 0.0;                                                 // sub-count position (acceleration model)
        bool braking = false;                                               // a stop ramping down (acceleration model)
        std::optional<std::chrono::steady_clock::time_point> settle_until;  // at rest, ":f" still running
        bool running = false;
        bool hide_running = false;  // ':f' reports at rest regardless (test knob)
        bool hold_running = false;  // ':f' reports running regardless (test knob)
        bool speed_mode = true;
        bool fast = false;
        char dir = '0';
        uint32_t t1 = 0;
        int64_t goto_target = kHome;
        int64_t frame_shift = 0;                          // physical = counts + frame_shift
        int64_t gear_gap = 0;                             // motor-to-shaft play, counts (test knob)
        int64_t shaft = kHome;                            // output shaft, physical frame
        std::chrono::steady_clock::time_point stop_at{};  // ramped ":K" deadline
        bool stopping = false;
        bool in_goto = false;
        bool init_done = true;
        // Home indexer: 0 = armed below the index, 0xFFFFFF = armed above,
        // else the latched count of the crossing.
        uint32_t indexer = 0;
        int start_count = 0;
        int stop_count = 0;
        int step_period_inquiries = 0;
        int short_landings = 0;    // goto landings to report stopped early (test knob)
        int64_t short_counts = 0;  // how far short of the target to report it (test knob)
        int coast_ms = 0;          // how long the remainder takes to arrive (test knob)
        bool coasting = false;     // counts still creeping with ":f" reading stopped
        int64_t coast_target = 0;
        double coast_cps = 0.0;
        int commands_while_coasting = 0;         // motion frames received while coasting
        int failed_status_replies = 0;           // ":f" inquiries to answer "!0" (test knob)
        int failed_status_replies_on_start = 0;  // moved into failed_status_replies at the next ":J"
        bool stopped_reply_on_start = false;     // arms stopped_reply at the next ":J"
        bool stopped_reply = false;              // the next ":f" reads stopped
        double goto_cps = 0.0;                   // a slow GOTO's ":I" rate; 0 = kGotoDegPerSec
        int drop_step_period_writes = 0;         // ":I" writes to ack-but-ignore (test knob)
        int wrong_restart_latches = 0;           // ":J" restarts to latch at the wrong rate (test knob)

        double wrong_restart_factor = 2.0;  // how wrong (test knob)
        int stall_live_rate_writes = 0;     // ":I" writes on a running axis to store but not apply (test knob)
        int ignore_start_relatches = 0;     // ":J" kicks on a running axis that must NOT re-latch T1 (test knob)
        int reject_starts = 0;              // ":J" to refuse with "!2" (test knob)
        int reject_but_start = 0;           // ":J" to answer "!4" and still run (test knob)
        int reject_instant_stops = 0;       // ":L" to refuse with "!2" (test knob)
        int ignore_instant_stops = 0;       // ":L" to ack and not act on (test knob, open-astro#2407)
        int ignore_ramped_stops = 0;        // ":K" to ack and not act on (test knob)
        int reject_ramped_stops = 0;        // ":K" to refuse with "!2" (test knob, open-astro#2407)
        int64_t home_index_counts = kHome;
        // Set from the injected clock in the constructor.
        std::chrono::steady_clock::time_point last{};

        void advance(std::chrono::steady_clock::time_point t) {
            if (accel > 0.0) {
                advance_accelerated(t);
                return;
            }
            double dt = std::chrono::duration<double>(t - last).count();
            last = t;
            if (stopping && t >= stop_at) {
                running = false;
                stopping = false;
                in_goto = false;
            }
            if (dt <= 0.0) {
                return;
            }
            if (!running) {
                // A landing reported stopped early: the last counts are still
                // arriving even though ":f" says the axis is idle.
                if (coasting) {
                    int64_t before_coast = counts;
                    double dir_sign = coast_target >= counts ? 1.0 : -1.0;
                    double step = coast_cps * dt;
                    double remaining = std::abs(static_cast<double>(coast_target - counts));
                    if (step >= remaining) {
                        counts = coast_target;
                        coasting = false;
                    } else {
                        counts += static_cast<int64_t>(std::llround(dir_sign * step));
                    }
                    latch_indexer(before_coast);
                    follow_shaft();
                }
                return;
            }
            int64_t before = counts;
            if (in_goto) {
                double dir_sign = goto_target >= counts ? 1.0 : -1.0;
                double step = (goto_cps > 0.0 ? goto_cps : kGotoDegPerSec * cpr / 360.0) * dt;
                double remaining = std::abs(static_cast<double>(goto_target - counts));
                if (step >= remaining) {
                    running = false;
                    in_goto = false;
                    if (short_landings > 0 && short_counts > 0 && coast_ms > 0) {
                        --short_landings;
                        // Stop short and creep the remainder in while ":f"
                        // already reads stopped.
                        counts = goto_target - static_cast<int64_t>(std::llround(dir_sign * short_counts));
                        coasting = true;
                        coast_target = goto_target;
                        coast_cps = static_cast<double>(short_counts) / (static_cast<double>(coast_ms) / 1000.0);
                    } else {
                        counts = goto_target;
                    }
                } else {
                    counts += static_cast<int64_t>(std::llround(dir_sign * step));
                }
            } else {
                // Carry the sub-count remainder across calls. Rounding each
                // increment on its own and still advancing `last` by the whole
                // dt threw the fraction away every time advance() ran, so the
                // modelled rate depended on how often a test polled: at a guide
                // rate of ~24 counts/s a 50 ms poll adds llround(1.2) = 1, and a
                // pulse delivered ~79% of its counts (open-astro#306). Slew rates
                // were unaffected (~19,000 counts/s), which is why only the guide
                // and tracking regime showed it.
                const double exact = rate_counts * dt + count_frac;
                const double whole = std::trunc(exact);
                count_frac = exact - whole;
                counts += static_cast<int64_t>(whole);
            }
            latch_indexer(before);
            follow_shaft();
        }

        // The acceleration model: velocity ramps at `accel` toward the goto cruise (braking in time to land on the
        // target), the speed-mode rate, or 0 for a stop; steady stretches are stepped in one go, ramps in 1 ms steps.
        void advance_accelerated(std::chrono::steady_clock::time_point t) {
            double remaining_dt = std::chrono::duration<double>(t - last).count();
            last = t;
            if (settle_until.has_value() && t >= *settle_until) {
                settle_until.reset();
                running = false;
            }
            if (!running || settle_until.has_value() || remaining_dt <= 0.0) return;
            constexpr double kStep = 0.001;
            const double goto_cruise = goto_cps > 0.0 ? goto_cps : kGotoDegPerSec * cpr / 360.0;
            while (remaining_dt > 0.0) {
                const int64_t before = counts;
                double target_vel = rate_counts;
                double to_go = 0.0;
                if (braking) {
                    target_vel = 0.0;
                } else if (in_goto) {
                    to_go = static_cast<double>(goto_target) - exact;
                    const double brake_distance = vel * vel / (2.0 * accel);
                    target_vel = std::abs(to_go) <= brake_distance ? 0.0 : std::copysign(goto_cruise, to_go);
                }
                double h = std::min(remaining_dt, kStep);
                const bool steady = vel == target_vel && !(in_goto && !braking);
                if (steady) h = remaining_dt;  // constant rate: one step
                const double dv = std::clamp(target_vel - vel, -accel * h, accel * h);
                exact += (vel + dv / 2.0) * h;
                vel += dv;
                remaining_dt -= h;
                const bool landed =
                    in_goto && !braking && (vel == 0.0 || (static_cast<double>(goto_target) - exact) * to_go <= 0.0);
                if (landed) exact = static_cast<double>(goto_target);
                counts = static_cast<int64_t>(std::llround(exact));
                latch_indexer(before);
                follow_shaft();
                if (landed || (braking && vel == 0.0)) {
                    vel = 0.0;
                    braking = false;
                    in_goto = false;
                    // At rest `remaining_dt` before t, so the settle runs from then, not from this read.
                    settle_until = t -
                                   std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                       std::chrono::duration<double>(remaining_dt)) +
                                   settle;
                    if (*settle_until <= t) {
                        settle_until.reset();
                        running = false;
                    }
                    return;
                }
            }
        }

        // The play rule: the shaft moves only when the motor pushes it, so it
        // stays within [motor - gear_gap, motor]. Each advance() step is
        // monotonic, so applying the rule at its end point is exact.
        void follow_shaft() {
            const int64_t motor = counts + frame_shift;
            shaft = std::min(motor, std::max(shaft, motor - gear_gap));
        }

        // Latch the home index on a crossing while armed.
        void latch_indexer(int64_t before) {
            if (indexer != 0 && indexer != 0xFFFFFF) {
                return;
            }
            bool was_below = before < home_index_counts;
            bool is_below = counts < home_index_counts;
            if (was_below != is_below) {
                indexer = static_cast<uint32_t>(home_index_counts & 0xFFFFFF);
            }
        }

        void arm_indexer() { indexer = counts < home_index_counts ? 0u : 0xFFFFFFu; }
    };

    // The injected clock: virtual under a FakeTaskClock, real by default.
    std::chrono::steady_clock::time_point now() const { return clock_.now(); }

    // Caller holds mutex_.
    int frame_count(char cmd) const {
        if (cmd == 0) {
            return total_frames_;
        }
        return frames_by_cmd_[static_cast<unsigned char>(cmd)];
    }

    Axis& ax(int axis) { return axes_[axis == 2 ? 1 : 0]; }

    static std::string u24(uint32_t v) {
        static const char* hex = "0123456789ABCDEF";
        std::string out(6, '0');
        out[0] = hex[(v >> 4) & 0xF];
        out[1] = hex[v & 0xF];
        out[2] = hex[(v >> 12) & 0xF];
        out[3] = hex[(v >> 8) & 0xF];
        out[4] = hex[(v >> 20) & 0xF];
        out[5] = hex[(v >> 16) & 0xF];
        return out;
    }

    static uint32_t parse_u24(const std::string& d) {
        auto nib = [](char c) -> uint32_t {
            if (c >= '0' && c <= '9') return static_cast<uint32_t>(c - '0');
            if (c >= 'A' && c <= 'F') return static_cast<uint32_t>(c - 'A' + 10);
            if (c >= 'a' && c <= 'f') return static_cast<uint32_t>(c - 'a' + 10);
            return 0;
        };
        if (d.size() < 6) return 0;
        return (nib(d[0]) << 4 | nib(d[1])) | (nib(d[2]) << 4 | nib(d[3])) << 8 | (nib(d[4]) << 4 | nib(d[5])) << 16;
    }

public:
    /// One framed command in, the reply (without the trailing CR) out. Counts the
    /// frame, logs motion frames and applies the command to the axis model.
    std::string handle(const std::string& frame) {
        if (frame.size() < 3 || frame[0] != ':') {
            return "!3";
        }
        char cmd = frame[1];
        int axis = frame[2] - '0';
        std::string data = frame.substr(3);
        if (axis == 3 && cmd == 'j') axis = 1;  // the rig board (MC 3.47) answers ":j3" with axis 1's count
        if (axis != 1 && axis != 2) {
            return "!0";
        }
        std::lock_guard<std::mutex> lock(mutex_);
        Axis& a = ax(axis);
        a.advance(now());
        ++total_frames_;
        ++frames_by_cmd_[static_cast<unsigned char>(cmd)];
        if (std::strchr("GSIJKLE", cmd) != nullptr) {
            motion_log_.push_back(frame);
            a.commands_while_coasting += a.coasting ? 1 : 0;
        }
        frames_cv_.notify_all();
        if (int& left = scripted_left_[static_cast<unsigned char>(cmd)]; left > 0) {
            if (int& skip = scripted_skip_[static_cast<unsigned char>(cmd)]; skip > 0) {
                --skip;
            } else {
                --left;
                return scripted_reply_[static_cast<unsigned char>(cmd)];
            }
        }
        bool was_running_on_start = false;  // ":J" only; declared here to not cross case labels
        switch (cmd) {
            case 'e':
                if (garbled_version_replies_) {
                    return "=ZZZZZZ";  // right length (no mis-pair resend), not hex
                }
                return "=" + profile_.version_reply;
            case 'a':
                return "=" + u24(a.cpr);
            case 'b':
                return "=" + u24(kTimerFreq);
            case 'g':
                return "=" + profile_.high_speed_ratio_reply;
            case 's':
                if (!profile_.steps_per_worm) return "!0";
                return "=" + u24(*profile_.steps_per_worm);
            case 'j':
                return "=" + u24(static_cast<uint32_t>(a.counts & 0xFFFFFF));
            case 'f': {
                if (a.failed_status_replies > 0) {
                    --a.failed_status_replies;
                    return "!0";
                }
                static const char* hex = "0123456789ABCDEF";
                uint32_t n0 = (a.speed_mode ? 1u : 0u) | (a.dir == '1' ? 2u : 0u) | (a.fast ? 4u : 0u);
                const bool force_stopped = a.stopped_reply;
                a.stopped_reply = false;
                uint32_t n1 = !force_stopped && !a.hide_running && (a.running || a.hold_running) ? 1u : 0u;
                uint32_t n2 = a.init_done ? 1u : 0u;
                std::string out = "=";
                out += hex[n0];
                out += hex[n1];
                out += hex[n2];
                return out;
            }
            case 'E': {
                if (a.running) return "!2";
                int64_t fresh = static_cast<int64_t>(parse_u24(data));
                a.frame_shift += a.counts - fresh;  // physical position unchanged
                a.counts = fresh;
                return "=";
            }
            case 'F':
                a.init_done = true;
                return "=";
            case 'G':
                if (data.size() < 2) return "!1";
                // mode: '0' goto fast, '1' speed slow, '2' goto slow, '3' speed fast
                a.speed_mode = data[0] == '1' || data[0] == '3';
                a.fast = data[0] == '0' || data[0] == '3';
                a.in_goto = !a.speed_mode;
                a.dir = data[1];
                return "=";
            case 'S':
                a.goto_target = static_cast<int64_t>(parse_u24(data));
                return "=";
            case 'I': {
                if (a.drop_step_period_writes > 0) {
                    --a.drop_step_period_writes;
                    return "=";  // acked, not stored -- ":i" will disagree
                }
                a.t1 = parse_u24(data);
                if (a.running && a.stall_live_rate_writes > 0) {
                    --a.stall_live_rate_writes;
                    // Stored (":i" readback matches) but NOT applied to the
                    // spinning motor -- only a fresh ":J" latches it.
                    return "=";
                }
                double cps = a.t1 > 0 ? static_cast<double>(kTimerFreq) / a.t1 : 0.0;
                a.rate_counts = a.dir == '1' ? -cps : cps;
                return "=";
            }
            case 'i':  // inquire the T1 step period last written with ":I"
                ++a.step_period_inquiries;
                if (profile_.step_period_readback_all_ones) {
                    return "=" + u24(0xFFFFFF);
                }
                return "=" + u24(static_cast<uint32_t>(a.t1 & 0xFFFFFF));
            case 'J':
                if (a.reject_starts > 0) {
                    --a.reject_starts;
                    return "!2";  // refused: nothing applied
                }
                if (a.reject_but_start > 0) {
                    --a.reject_but_start;
                    a.exact = static_cast<double>(a.counts);
                    a.running = true;
                    a.stopping = false;
                    return "!4";  // refused as not initialized, and turning all the same
                }
                ++a.start_count;
                a.failed_status_replies += a.failed_status_replies_on_start;
                a.failed_status_replies_on_start = 0;
                a.stopped_reply = a.stopped_reply_on_start;
                a.stopped_reply_on_start = false;
                was_running_on_start = a.running;
                if (!was_running_on_start) {
                    // Only a genuinely fresh start (from stopped) has no
                    // remainder to carry. An in-place re-kick on an already-
                    // running axis -- the RA pulse path re-sends ":I"/":J" at
                    // dispatch AND at restore -- must keep the fraction, or it
                    // silently discards up to one count each time (open-astro#603
                    // review, mirroring the same bug this branch fixed for the
                    // cadence-independent Dec/speed-mode path).
                    a.count_frac = 0.0;
                }
                a.coasting = false;  // a fresh command supersedes any coast
                if (!was_running_on_start) {
                    a.exact = static_cast<double>(a.counts);
                    a.vel = 0.0;
                }
                a.settle_until.reset();
                a.braking = false;
                a.running = true;
                a.stopping = false;
                if (a.in_goto) {
                    a.goto_target &= 0xFFFFFF;
                    // A slow GOTO (mode '2') runs at the ":I" rate, a fast one at kGotoDegPerSec.
                    a.goto_cps = !a.fast && a.t1 > 0 ? static_cast<double>(kTimerFreq) / a.t1 : 0.0;
                } else if (a.ignore_start_relatches > 0) {
                    --a.ignore_start_relatches;  // acked, preset still not applied
                } else {
                    // Re-latch the current T1 preset into the running rate --
                    // this is what makes a ":J" kick after a stalled live
                    // ":I" actually take effect.
                    double cps = a.t1 > 0 ? static_cast<double>(kTimerFreq) / a.t1 : 0.0;
                    if (!was_running_on_start && a.wrong_restart_latches > 0) {
                        --a.wrong_restart_latches;
                        cps *= a.wrong_restart_factor;  // latched wrong: #432
                    }
                    a.rate_counts = a.dir == '1' ? -cps : cps;
                }
                return "=";
            case 'K':  // ramped stop: keeps running for stop_ramp_ms_ first
                if (a.reject_ramped_stops > 0) {
                    --a.reject_ramped_stops;
                    return "!2";
                }
                ++a.stop_count;
                if (a.ignore_ramped_stops > 0) {
                    --a.ignore_ramped_stops;
                    return "=";  // acked, and the axis runs on
                }
                a.coasting = false;  // an explicit stop ends the landing coast
                if (a.accel > 0.0) {
                    a.braking = a.running && !a.settle_until.has_value();
                } else if (a.running && stop_ramp_ms_ > 0) {
                    // A second ":K" on an axis already braking leaves the brake
                    // running: the ramp ends where the first stop put it.
                    if (!a.stopping) {
                        a.stopping = true;
                        a.stop_at = now() + std::chrono::milliseconds(stop_ramp_ms_);
                    }
                } else {
                    a.running = false;
                    a.in_goto = false;
                }
                return "=";
            case 'L':  // instant stop
                if (a.reject_instant_stops > 0) {
                    --a.reject_instant_stops;
                    return "!2";
                }
                ++a.stop_count;
                if (a.ignore_instant_stops > 0) {
                    --a.ignore_instant_stops;
                    return "=";  // acked, and the axis runs on
                }
                a.coasting = false;  // an explicit stop ends the landing coast
                if (a.accel > 0.0 && profile_.instant_stop_ramps) {
                    a.braking = a.running && !a.settle_until.has_value();
                    return "=";
                }
                a.running = false;
                a.stopping = false;
                a.in_goto = false;
                a.vel = 0.0;
                a.settle_until.reset();
                return "=";
            case 'q': {
                uint32_t inquiry = parse_u24(data);
                if (inquiry == 0x000001) return "=" + u24(profile_.features);
                if (inquiry == 0x000000) return "=" + u24(a.indexer);
                return "!0";
            }
            case 'W': {
                uint32_t w = parse_u24(data);
                if (w == 0x000008) {
                    a.arm_indexer();
                    return "=";
                }
                return "=";
            }
            case 'D':
                return "=" +
                       u24(profile_.sidereal_period != 0
                               ? profile_.sidereal_period
                               : static_cast<uint32_t>(std::llround(kTimerFreq * 360.0 / a.cpr / kSiderealDegPerSec)));
            case 'h':
                return "=" + u24(static_cast<uint32_t>(a.goto_target));
            case 'O':
            case 'P':
            case 'V':
                return "=";
            default:
                return "!0";
        }
    }

protected:
    FakeMountProfile profile_;
    alpacacore::util::TaskClock& clock_;
    std::vector<std::string> motion_log_;
    std::mutex mutex_;
    std::condition_variable frames_cv_;
    int total_frames_ = 0;
    std::array<int, 256> frames_by_cmd_{};
    int stop_ramp_ms_ = 0;
    bool garbled_version_replies_ = false;  // ":e" replies made unparseable (test knob)
    std::array<std::string, 256> scripted_reply_{};  // answer_next(): the verbatim reply per command
    std::array<int, 256> scripted_left_{};           // answer_next(): frames still to answer with it
    std::array<int, 256> scripted_skip_{};           // answer_next(): frames to answer as usual first
    Axis axes_[2];
};

}  // namespace alpacacore::test
