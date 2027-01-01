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

// open-astro#880, SynScan: the driver reports the handset's own position after
// a GOTO, and a handset that lands ~29" off in RA (EQM-35 Pro, 1.96 s of RA)
// fails ConformU's +/-10" SlewToCoordinates check. The driver re-issues the
// GOTO from the handset's own readback until the landing is inside tolerance.
// The fake lands every GOTO a fixed RA offset away from what it was told, re-rolls that by one second of RA on
// every other GOTO when `reroll` is set (as the handset does: two GOTOs with an identical aim landed 194 counts
// apart), and executes the driver's timed guide-rate moves exactly. A variable-rate `P` slew REPLACES tracking on
// the handset (measured on the EQM-35 Pro, open-astro#1030): the rate is the RA motor's own speed, westward in the
// sidereal direction for code 6 north of the equator and code 7 south of it, so the fake integrates RA at
// (sidereal - westward speed) and a `T` with a tracking mode resumes sidereal speed at once.
//
// open-astro#1030: the handset advances its local sidereal time once a second, so its RA readback after a GOTO is
// a sawtooth, exact right after the tick and one second of RA (15") low just before the next. With `sawtooth` set
// the fake reports RA that way, from its own epoch, so a test can sample the driver at a chosen phase.

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/motion_guards.h>
#include <alpacacore/util/pointing.h>
#include <alpacacore/vendor/synscan/synscan_protocol_wrapper.h>
#include <alpacacore/vendor/synscan/synscan_telescope_driver.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <numbers>
#include <set>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "concurrency_stress.h"  // settle_connected
#include "driver_rig.h"
#include "fake_mount_server.h"
#include "fake_synscan_handset.h"
#include "fake_task_clock.h"
#include "send_fault_guard.h"

namespace {

using Clock = std::chrono::steady_clock;

constexpr uint32_t kCountsMask = 0xFFFFFF;
// 1.96 s of RA (the offset measured on the EQM-35 Pro) in 24-bit counts: 1.96 / 86400 * 2^24.
constexpr uint32_t kRaOffsetCounts = 381;
// One second of RA in 24-bit counts: 2^24 / 86400.
constexpr double kCountsPerSecondOfRa = 194.18;
constexpr double kCountsPerArcsec = 1.0 / 0.0772;
constexpr double kSiderealArcsecPerSec = 15.0411;

struct LandingOffsetHandset {
    std::atomic<uint32_t> dec_raw{0x100000};
    std::atomic<int> goto_count{0};
    std::atomic<Clock::rep> goto_started{0};
    std::atomic<Clock::rep> first_goto_at{0};
    std::atomic<Clock::rep> second_goto_at{0};
    std::atomic<bool> goto_stopped{false};
    // Each GOTO lands this many counts past the commanded RA; multiplied by the GOTO ordinal when `growing`.
    std::atomic<uint32_t> ra_offset_counts{kRaOffsetCounts};
    std::atomic<bool> growing{false};
    std::atomic<int> goto_ms{300};
    // A real handset reports a GOTO it accepted in progress at the next `L`. Virtual time may run past goto_ms while
    // the driver is still on the socket, so the first `L` reads after each GOTO answer in progress (#2412's start
    // grace). Three, so the status poll reading one first cannot take the slew wait's.
    std::atomic<int> goto_status_unread{0};
    // When set, GOTO n (1-based, up to the array size) lands dec_offset_script[n-1] counts off the commanded Dec:
    // the random per-GOTO Dec scatter a SynScan handset shows on a real mount (#1027).
    std::atomic<bool> dec_scripted{false};
    std::array<std::atomic<int32_t>, 4> dec_offset_script{};
    // When set, GOTO n (1-based, up to the array size) lands ra_offset_script[n-1] further counts east: the ~49'
    // miss the EQM-35 Pro's handset makes on some targets (#1105). commanded_ra records each GOTO's aim.
    std::atomic<bool> ra_scripted{false};
    std::array<std::atomic<uint32_t>, 4> ra_offset_script{};
    std::array<std::atomic<uint32_t>, 4> commanded_ra{};
    std::array<std::atomic<uint32_t>, 4> commanded_dec{};
    // The handset acknowledges and reports a GOTO in progress but never moves (refused), or ends it this fraction of
    // the way to the aim (stopped by a limit); 1.0 is a normal GOTO (#2763).
    std::atomic<bool> refuse_goto{false};
    // A GOTO is counted and acknowledged but never reported in progress and never moves the mount.
    std::atomic<bool> unstarted{false};
    std::atomic<double> goto_fraction{1.0};
    // The once-a-second RA readback sawtooth (#1030), phased from `sawtooth_epoch`.
    std::atomic<bool> sawtooth{false};
    std::atomic<int> position_reads{0};  // precise `e` reads served
    std::atomic<int> status_reads{0};    // `L` slew-status reads served
    // The `e` reply with this 1-based ordinal (0: none) is held, still unanswered, until hold_e is cleared or 6 s of
    // real time pass; e_held is set while it waits.
    std::atomic<int> hold_e_at{0};
    // Read to hold after GOTO: 1 for the end measurement, 2 for the first hunt sample, 0 for neither.
    std::atomic<int> hold_e_after_goto{0};
    std::atomic<bool> hold_e{false};
    std::atomic<bool> e_held{false};
    // The held `e` reply and the driver's one retry answer garbage once the hold ends: a read that fails on demand.
    std::atomic<bool> fail_held_e{false};
    std::atomic<Clock::rep> sawtooth_epoch{0};
    // Every other GOTO lands one further second of RA east (#1030).
    std::atomic<bool> reroll{false};
    // A GOTO asked to move Dec by 16" or less lands this many counts off, alternating sign (backlash-shaped).
    std::atomic<int32_t> dec_short_move_scatter{0};
    // The handset takes no command and answers none (powered down behind a live TCP link).
    std::atomic<bool> mute{false};
    // Timed moves: `P` variable-rate start records the axis velocity; the stop applies the displacement.
    std::atomic<bool> ignore_nudges{false};
    std::atomic<int> nudge_starts{0};
    std::atomic<int> nudge_count{0};  // moves ended, by a stop or (RA) a tracking command
    // When set, a `T` halts tracking (tracking_mode 0) and gets no reply, so the write times out (#1722).
    std::atomic<bool> fail_t{false};
    // The site's hemisphere as the `w` reply reports it; it decides which RA code runs westward.
    std::atomic<bool> southern{false};
    // The handset p response. When it reports W the Dec motor runs in the opposite direction.
    std::atomic<char> pointing_state{'E'};
    // The `m` reply: 50 is an EQ mount (GermanPolar); 128..159 and 160 are Alt-Az.
    std::atomic<int> model_id{50};
    // The tracking mode the last `T` wrote, which `t` reports: 1 (on) until the first write.
    std::atomic<int> tracking_mode{1};
    // A variable-rate RA move replaces tracking on the handset, so `t` reads 0 until the next `T` write.
    std::atomic<bool> ra_move_halts_tracking{false};
    // RA motor: westward speed in arcsec/s (sidereal while tracking, 0 stopped), integrated into ra_raw.
    // Every access to ra_raw holds ra_motor_mutex: a served `e` read writes ra_raw back, so a case that writes it with
    // no lock can lose its write to a status poll. Cases use ra_now(), set_ra() and move_ra().
    std::mutex ra_motor_mutex;
    uint32_t ra_raw = 0x400000;
    double ra_westward_arcsec_per_s = kSiderealArcsecPerSec;
    double ra_carry_counts = 0.0;
    bool ra_moving = false;
    Clock::time_point ra_motor_since = Clock::now();
    // The handset's motors, GOTO timer and sawtooth read this clock: the real one by default, a case's
    // FakeTaskClock (the same one the driver waits on) after attach().
    alpacacore::util::TaskClock* clock = &alpacacore::util::default_task_clock();
    Clock::time_point now() const { return clock->now(); }
    void attach(alpacacore::util::TaskClock& task_clock) {
        std::lock_guard<std::mutex> lock(ra_motor_mutex);
        clock = &task_clock;
        ra_motor_since = task_clock.now();
    }
    std::atomic<Clock::rep> last_nudge_stop_at{0};
    // The motion commands (P, M, T, r) and the handshake's V in the order they reached the handset.
    std::mutex wire_mutex;
    std::vector<std::string> wire;
    void record_wire(const std::string& chunk) {
        std::lock_guard<std::mutex> lock(wire_mutex);
        wire.push_back(chunk);
    }
    std::vector<std::string> wire_log() {
        std::lock_guard<std::mutex> lock(wire_mutex);
        return wire;
    }
    std::array<std::atomic<double>, 2> axis_counts_per_s{};
    std::array<std::atomic<Clock::rep>, 2> axis_move_started{};

    double sawtooth_phase() const {
        const auto epoch = Clock::time_point(Clock::duration(sawtooth_epoch.load()));
        const double since = std::chrono::duration<double>(now() - epoch).count();
        return since - std::floor(since);
    }

    // Brings ra_raw up to now under the current RA motor speed. Caller holds ra_motor_mutex.
    void advance_ra_locked() {
        const auto current = now();
        const double elapsed = std::chrono::duration<double>(current - ra_motor_since).count();
        ra_motor_since = current;
        if (ignore_nudges.load()) {
            return;
        }
        ra_carry_counts += (kSiderealArcsecPerSec - ra_westward_arcsec_per_s) * elapsed * kCountsPerArcsec;
        const auto whole = static_cast<int32_t>(std::trunc(ra_carry_counts));
        ra_carry_counts -= whole;
        ra_raw = static_cast<uint32_t>(static_cast<int32_t>(ra_raw) + whole) & kCountsMask;
    }

    // Sets the RA motor speed; ends a running timed move when the new speed is a stop or tracking.
    void set_ra_motor(double westward_arcsec_per_s, bool starts_move) {
        std::lock_guard<std::mutex> lock(ra_motor_mutex);
        advance_ra_locked();
        ra_westward_arcsec_per_s = westward_arcsec_per_s;
        if (starts_move) {
            ra_moving = true;
            nudge_starts.fetch_add(1);
        } else if (ra_moving) {
            ra_moving = false;
            nudge_count.fetch_add(1);
            last_nudge_stop_at.store(now().time_since_epoch().count());
        }
    }

    double ra_motor_speed() {
        std::lock_guard<std::mutex> lock(ra_motor_mutex);
        return ra_westward_arcsec_per_s;
    }

    uint32_t ra_now() {
        std::lock_guard<std::mutex> lock(ra_motor_mutex);
        advance_ra_locked();
        return ra_raw;
    }

    // Puts the RA axis at `counts` (a Sync, a landing, a case's start position).
    void set_ra(uint32_t counts) {
        std::lock_guard<std::mutex> lock(ra_motor_mutex);
        advance_ra_locked();
        ra_raw = counts & kCountsMask;
    }

    // Moves the RA axis by `counts` with no command from the driver, as the handset keypad does.
    void move_ra(uint32_t counts) {
        std::lock_guard<std::mutex> lock(ra_motor_mutex);
        advance_ra_locked();
        ra_raw = (ra_raw + counts) & kCountsMask;
    }

    bool goto_in_progress() const {
        if (goto_count.load() == 0) return false;
        const auto started = Clock::time_point(Clock::duration(goto_started.load()));
        return !goto_stopped.load() && now() - started < std::chrono::milliseconds(goto_ms.load());
    }
};

std::string hex24(uint32_t raw) {
    char buf[16];
    std::snprintf(buf, sizeof(buf), "%06X00", raw & kCountsMask);
    return buf;
}

alpacacore::test::FakeMountServer::Responder responder(const std::shared_ptr<LandingOffsetHandset>& st) {
    return [st](const std::string& chunk) -> std::string {
        if (chunk.empty()) return "0#";
        if (st->mute.load()) return "";
        if (chunk[0] == 'P' || chunk[0] == 'M' || chunk[0] == 'T' || chunk[0] == 'r' || chunk[0] == 'V') {
            st->record_wire(chunk);
        }
        switch (chunk[0]) {
            case 'K':
                return std::string(1, chunk.size() > 1 ? chunk[1] : 'K') + "#";
            case 'e': {
                const int ordinal = st->position_reads.fetch_add(1) + 1;
                if (ordinal == st->hold_e_at.load()) {
                    st->e_held.store(true);
                    for (int i = 0; i < 6000 && st->hold_e.load(); ++i) {
                        std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    }
                    st->e_held.store(false);
                }
                if (st->fail_held_e.load() && ordinal >= st->hold_e_at.load() && ordinal <= st->hold_e_at.load() + 1) {
                    return "?#";
                }
                uint32_t ra = st->ra_now();
                if (st->sawtooth.load()) {
                    const auto low = static_cast<uint32_t>(std::lround(st->sawtooth_phase() * kCountsPerSecondOfRa));
                    ra = (ra + kCountsMask + 1 - low) & kCountsMask;
                }
                return hex24(ra) + "," + hex24(st->dec_raw.load()) + "#";
            }
            case 's':
            case 'r': {
                // Coordinate commands carry two 24-bit encoder values with a trailing 00 byte each.
                if (chunk.size() < 18) return "";
                const uint32_t ra = static_cast<uint32_t>(std::strtoul(chunk.substr(1, 6).c_str(), nullptr, 16));
                const uint32_t dec = static_cast<uint32_t>(std::strtoul(chunk.substr(10, 6).c_str(), nullptr, 16));
                if (chunk[0] == 's') {
                    st->set_ra(ra);
                    st->dec_raw.store(dec);
                    return "#";
                }
                if (st->unstarted.load()) {
                    st->goto_count.fetch_add(1);
                    return "#";
                }
                const int ordinal = st->goto_count.fetch_add(1) + 1;
                if (const int after_goto = st->hold_e_after_goto.load()) {
                    st->hold_e_at.store(st->position_reads.load() + after_goto);
                }
                st->set_ra_motor(kSiderealArcsecPerSec, false);  // a GOTO lands tracking
                uint32_t offset = st->ra_offset_counts.load() * (st->growing.load() ? ordinal : 1U);
                if (st->reroll.load() && ordinal % 2 == 0) {
                    offset += static_cast<uint32_t>(std::lround(kCountsPerSecondOfRa));
                }
                if (ordinal <= static_cast<int>(st->commanded_ra.size())) {
                    st->commanded_ra[static_cast<std::size_t>(ordinal - 1)].store(ra);
                    st->commanded_dec[static_cast<std::size_t>(ordinal - 1)].store(dec);
                }
                if (st->ra_scripted.load() && ordinal <= static_cast<int>(st->ra_offset_script.size())) {
                    offset += st->ra_offset_script[static_cast<std::size_t>(ordinal - 1)].load();
                }
                const int32_t requested_dec_move = static_cast<int32_t>(dec) - static_cast<int32_t>(st->dec_raw.load());
                const uint32_t start_ra = st->ra_now();
                const uint32_t start_dec = st->dec_raw.load();
                uint32_t landed_ra = (ra + offset) & kCountsMask;
                int32_t dec_offset = 0;
                if (st->dec_scripted.load() && ordinal <= static_cast<int>(st->dec_offset_script.size())) {
                    dec_offset = st->dec_offset_script[static_cast<std::size_t>(ordinal - 1)].load();
                }
                if (st->dec_short_move_scatter.load() != 0 && std::abs(requested_dec_move) <= 210) {
                    dec_offset +=
                        ordinal % 2 == 0 ? st->dec_short_move_scatter.load() : -st->dec_short_move_scatter.load();
                }
                st->dec_raw.store(static_cast<uint32_t>(static_cast<int32_t>(dec) + dec_offset) & kCountsMask);
                if (st->refuse_goto.load() || st->goto_fraction.load() < 1.0) {
                    const double fraction = st->refuse_goto.load() ? 0.0 : st->goto_fraction.load();
                    const auto signed24 = [](uint32_t delta) {
                        return static_cast<int32_t>((delta & kCountsMask) << 8) >> 8;
                    };
                    const int32_t ra_travel = signed24(landed_ra - start_ra);
                    const int32_t dec_travel = signed24(st->dec_raw.load() - start_dec);
                    landed_ra = start_ra + static_cast<uint32_t>(std::lround(ra_travel * fraction));
                    st->dec_raw.store((start_dec + static_cast<uint32_t>(std::lround(dec_travel * fraction))) &
                                      kCountsMask);
                }
                st->set_ra(landed_ra);
                st->goto_started.store(st->now().time_since_epoch().count());
                st->goto_status_unread.store(3);
                if (ordinal == 1) st->first_goto_at.store(st->goto_started.load());
                if (ordinal == 2) st->second_goto_at.store(st->goto_started.load());
                st->goto_stopped.store(false);
                return "#";
            }
            case 'L':
                st->status_reads.fetch_add(1);
                if (st->unstarted.load()) return "0#";
                if (st->goto_status_unread.fetch_sub(1) > 0 && !st->goto_stopped.load()) return "1#";
                return st->goto_in_progress() ? "1#" : "0#";
            case 'M':
                st->goto_stopped.store(true);
                return "#";
            case 'P': {
                if (chunk.size() >= 8 && chunk[1] == 3 && chunk[2] == 16 && chunk[4] == 0 && chunk[5] == 0) {
                    st->goto_stopped.store(true);
                }
                if (chunk.size() >= 8 && chunk[1] == 2 && chunk[2] == 16 && chunk[4] == 0) {
                    st->set_ra_motor(0.0, false);  // fixed-rate RA stop
                }
                if (chunk.size() >= 8 && chunk[1] == 3 && chunk[2] == 16) {
                    const double rate_arcsec =
                        ((static_cast<unsigned char>(chunk[4]) << 8) | static_cast<unsigned char>(chunk[5])) / 4.0;
                    const int westward_code = st->southern.load() ? 7 : 6;
                    const double westward = chunk[3] == westward_code ? rate_arcsec : -rate_arcsec;
                    st->set_ra_motor(westward, rate_arcsec != 0.0);
                    if (st->ra_move_halts_tracking.load() && rate_arcsec != 0.0) st->tracking_mode.store(0);
                }
                if (chunk.size() >= 8 && chunk[1] == 3 && chunk[2] == 17) {
                    const std::size_t axis = 1;
                    const double rate_arcsec =
                        ((static_cast<unsigned char>(chunk[4]) << 8) | static_cast<unsigned char>(chunk[5])) / 4.0;
                    if (rate_arcsec == 0.0) {
                        const double counts_per_s = st->axis_counts_per_s[axis].exchange(0.0);
                        if (counts_per_s != 0.0) {
                            const auto started = Clock::time_point(Clock::duration(st->axis_move_started[axis].load()));
                            const double elapsed = std::chrono::duration<double>(st->now() - started).count();
                            const auto moved = static_cast<int32_t>(std::lround(counts_per_s * elapsed));
                            if (!st->ignore_nudges.load()) {
                                st->dec_raw.store(
                                    static_cast<uint32_t>(static_cast<int32_t>(st->dec_raw.load()) + moved) &
                                    kCountsMask);
                            }
                            st->nudge_count.fetch_add(1);
                            st->last_nudge_stop_at.store(st->now().time_since_epoch().count());
                        }
                    } else {
                        const char north = st->pointing_state.load() == 'W' ? 7 : 6;
                        st->axis_counts_per_s[axis].store((chunk[3] == north ? 1.0 : -1.0) * rate_arcsec *
                                                          kCountsPerArcsec);
                        st->axis_move_started[axis].store(st->now().time_since_epoch().count());
                        st->nudge_starts.fetch_add(1);
                    }
                }
                return "#";
            }
            case 'T':
                if (st->fail_t.load()) {
                    st->tracking_mode.store(0);
                    return "";
                }
                st->tracking_mode.store(chunk.size() > 1 ? static_cast<unsigned char>(chunk[1]) : 0);
                st->set_ra_motor(chunk.size() > 1 && chunk[1] != 0 ? kSiderealArcsecPerSec : 0.0, false);
                return "#";
            case 'p':
                return std::string(1, st->pointing_state.load()) + "#";
            case 'm':
                return std::string(1, static_cast<char>(st->model_id.load())) + "#";
            case 't':  // tracking mode read
                return std::string(1, static_cast<char>(st->tracking_mode.load())) + "#";
            case 'w': {
                std::string location(8, '\0');
                if (st->southern.load()) {
                    location[0] = '\x29';  // 41 degrees
                    location[3] = '\x01';  // D: 1 = south
                }
                return location + "#";
            }
            case 'W':
                return "#";
            case 'h':
                return alpacacore::test::synscan_time_reply();
            default:
                return "0#";
        }
    };
}

// A 15"/s guide rate (the driver's 1x sidereal ceiling) halves the timed landing moves in tests.
void use_fast_guide_rate(alpacacore::TelescopeDriver& driver) {
    driver.set_guide_rate(alpacacore::GuideRate{15.0 / 3600.0, 15.0 / 3600.0});
}

alpacacore::vendor::synscan::ConnectionInfo endpoint(int port, int response_timeout_ms = 1000) {
    alpacacore::vendor::synscan::ConnectionInfo info;
    info.type = alpacacore::vendor::synscan::ConnectionType::Network;
    info.host = "127.0.0.1";
    info.tcp_port = port;
    info.response_timeout_ms = response_timeout_ms;
    return info;
}

// Virtual time. The driver's waits (landing moves, settle, hunt ticks, the async tasks) and the fake handset's
// motors and sawtooth share one FakeTaskClock per case; a test advances it, it never sleeps.
constexpr auto kVirtualStep = std::chrono::milliseconds(10);
// A positive wait ends on the real clock: any parked task satisfies step_virtual, so virtual time can run out in
// milliseconds while the driver is still on the socket.
constexpr auto kRealLimit = std::chrono::seconds(60);

// One step: once the driver is parked on the clock, advance it by kVirtualStep and wait for the woken task to
// settle, so no step lands between two of its waits. Returns false when nothing was parked within 20 ms of real
// time (the driver is on the socket or the op is done).
// `min_waiters` is the number of parked tasks that counts as "the driver is parked": a case whose paused status poll
// keeps one wait of its own on the clock passes its count plus one, or every step advances while the driver is on
// the socket and the virtual time it measures grows with the real time the socket took (#2049).
// `idle` (with min_waiters 1) is the threads parked before the operation started, such as the status poll: the step
// waits for a thread outside it, so virtual time does not run past the GOTO start grace while the operation's thread
// is off the clock, descheduled before its first `L` (#2982).
bool step_virtual(alpacacore::test::FakeTaskClock& clock, std::size_t min_waiters = 1,
                  const std::set<std::thread::id>& idle = {}) {
    const bool parked = min_waiters == 1 && !idle.empty()
                            ? clock.wait_for_waiter_other_than(idle, std::chrono::milliseconds(20))
                            : clock.wait_for_waiters(min_waiters, std::chrono::milliseconds(20));
    if (!parked) {
        return false;
    }
    clock.advance(kVirtualStep);
    clock.wait_for_woken_settled(std::chrono::seconds(2));
    return true;
}

// The threads parked on the clock before an operation starts (step_virtual()'s `idle`): the status poll, once it has
// parked (a poll still on the socket would be missed and counted again). Empty when nothing parks within 2 s.
std::set<std::thread::id> parked_threads(alpacacore::test::FakeTaskClock& clock) {
    clock.wait_for_waiters(1, std::chrono::seconds(2));
    return clock.waiter_threads();
}

// Moves virtual time by `duration` with nothing in flight (an idle gap between two reads).
void advance_idle(alpacacore::test::FakeTaskClock& clock, std::chrono::milliseconds duration) {
    clock.advance(duration);
    clock.wait_for_woken_settled(std::chrono::seconds(2));
}

// AbortSlew returns once its stops are sent; steps virtual time until the slew slot has verified them and Slewing
// reads false (#3202). Bounded at 200 steps.
void advance_until_abort_verified(alpacacore::test::FakeTaskClock& clock, alpacacore::TelescopeDriver& driver) {
    for (int i = 0; i < 200 && driver.get_slewing(); ++i) {
        advance_idle(clock, std::chrono::milliseconds(250));
    }
}

// Runs a blocking driver call on its own thread and steps virtual time until it returns, then rethrows what it
// threw. Bounded by 120 s of real time. `min_waiters` is step_virtual's.
template <typename Fn>
void run_virtual(alpacacore::test::FakeTaskClock& clock, Fn&& fn, std::size_t min_waiters = 1) {
    std::exception_ptr error;
    std::atomic<bool> done{false};
    const auto idle = parked_threads(clock);
    std::thread caller([&] {
        try {
            fn();
        } catch (...) {
            error = std::current_exception();
        }
        done.store(true);
    });
    const auto real_deadline = Clock::now() + std::chrono::seconds(120);
    while (!done.load() && Clock::now() < real_deadline) {
        step_virtual(clock, min_waiters, idle);
    }
    while (!done.load()) {
        clock.advance(std::chrono::hours(1));  // release a hung caller so the thread can join
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    caller.join();
    if (error) std::rethrow_exception(error);
}

// Runs a blocking driver call on its own thread and steps virtual time only while that thread waits on the clock,
// then rethrows what it threw. Not a waiter count: the status poll and a body the call supersedes park on the same
// clock, so a count can be met before the call has even started, and virtual time then runs ahead of it (the #880
// AbortSlew case read 5.35 s on arm64 CI). Bounded by 120 s of real time.
template <typename Fn>
void run_virtual_on_own_thread(alpacacore::test::FakeTaskClock& clock, Fn&& fn) {
    std::exception_ptr error;
    std::atomic<bool> done{false};
    std::atomic<std::thread::id> caller_id{};
    std::thread caller([&] {
        caller_id.store(std::this_thread::get_id());
        try {
            fn();
        } catch (...) {
            error = std::current_exception();
        }
        done.store(true);
    });
    const auto real_deadline = Clock::now() + std::chrono::seconds(120);
    while (!done.load() && Clock::now() < real_deadline) {
        const auto id = caller_id.load();
        if (id == std::thread::id{} || !clock.wait_for_waiter_thread(id, std::chrono::milliseconds(20))) {
            continue;
        }
        clock.advance(kVirtualStep);
        clock.wait_for_woken_settled(std::chrono::seconds(2));
    }
    while (!done.load()) {
        clock.advance(std::chrono::hours(1));  // release a hung caller so the thread can join
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    caller.join();
    if (error) std::rethrow_exception(error);
}

// Steps `done` out of a parked thread: virtual time jumps ahead until the flag is set.
void release_until(alpacacore::test::FakeTaskClock& clock, const std::atomic<bool>& done) {
    while (!done.load()) {
        clock.advance(std::chrono::hours(1));
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
}

// Joins `thread` when the scope ends, after `release` has let it finish, so a REQUIRE that throws while the thread
// is still joinable reports as a failure instead of std::terminate. A thread already joined is left alone.
struct ScopedJoin {
    std::thread& thread;
    std::function<void()> release;
    ~ScopedJoin() {
        if (!thread.joinable()) return;
        release();
        thread.join();
    }
};

std::unique_ptr<alpacacore::TelescopeDriver> make_driver(int port, alpacacore::util::TaskClock& clock,
                                                         int response_timeout_ms = 1000) {
    return alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, endpoint(port, response_timeout_ms), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt,
        std::nullopt, std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
}

// The getters serve the polled frame (decision 0010), so a case that reads the RA at a chosen sawtooth phase takes
// one frame at that phase first.
double ra_error_arcsec(alpacacore::TelescopeDriver& driver, double target_hours) {
    alpacacore::vendor::synscan::poll_status_now_for_testing(driver);
    return std::abs(driver.get_right_ascension() - target_hours) * 15.0 * 3600.0;
}

double dec_error_arcsec(alpacacore::TelescopeDriver& driver, double target_degrees) {
    return std::abs(driver.get_declination() - target_degrees) * 3600.0;
}

constexpr double kTargetRa = 5.5;
constexpr double kTargetDec = 20.0;
// ConformU's SlewToCoordinates tolerance.
constexpr double kConformUToleranceArcsec = 10.0;

// The EQM-35 Pro on its HC 06.03.00 handset (#1027): a GOTO lands RA +10.4" east (systematic) and Dec up to
// 10" off at random; a GOTO asked to move Dec by 16" or less lands worse (7.3" mean, 19.4" max on 2026-10-13),
// so a Dec residual is never chased with another GOTO.
void script_rig_dec_scatter(LandingOffsetHandset& st) {
    st.ra_offset_counts.store(135);                              // 10.4"
    const std::array<int32_t, 4> dec_counts{124, 1, -139, -10};  // the first GOTO lands Dec 9.6" off
    st.dec_short_move_scatter.store(150);
    for (std::size_t i = 0; i < dec_counts.size(); ++i) {
        st.dec_offset_script[i].store(dec_counts[i]);
    }
    st.dec_scripted.store(true);
}

// Advances virtual time until the fake's sawtooth is at `phase` (0..1) of its second, to the millisecond.
void advance_to_sawtooth_phase(alpacacore::test::FakeTaskClock& clock, const LandingOffsetHandset& st, double phase) {
    double wait = phase - st.sawtooth_phase();
    if (wait < 0.0) wait += 1.0;
    advance_idle(clock, std::chrono::milliseconds(std::lround(wait * 1000.0)));
}

// Counts the SynScan WARN that reports a landing still off after the last refinement pass. The sink may be
// called from the async slew thread, so the count is atomic.
struct LandingWarnCounter {
    std::atomic<int> warns{0};
    alpacacore::logging::LogSink previous = alpacacore::logging::get_log_sink();
    LandingWarnCounter() {
        alpacacore::logging::set_log_sink(
            [this](alpacacore::logging::LogLevel level, std::string_view component, std::string_view message) {
                if (level == alpacacore::logging::LogLevel::Warn && component == "SynScan" &&
                    message.find("refinement passes") != std::string_view::npos) {
                    warns.fetch_add(1);
                }
            });
    }
    ~LandingWarnCounter() { alpacacore::logging::set_log_sink(previous); }
    LandingWarnCounter(const LandingWarnCounter&) = delete;
    LandingWarnCounter& operator=(const LandingWarnCounter&) = delete;
};

}  // namespace

TEST_CASE(
    "SynScan GOTO landing - SlewToCoordinates finishes a GOTO the handset lands 29 arcsec off with a timed move (#880)",
    "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);

    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }));

    CHECK(ra_error_arcsec(*driver, kTargetRa) < 3.0);
    CHECK(dec_error_arcsec(*driver, kTargetDec) < 3.0);
    CHECK(st->goto_count.load() == 1);  // never another GOTO: the handset re-rolls each landing by a second
    CHECK(st->nudge_count.load() >= 1);
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO landing - a Dec-only refinement pass leaves the RA aim alone (#1030)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    // An Alt-Az mount finishes every landing round with a re-GOTO (no timed moves), so the round's aim decides where
    // RA ends up: RA inside the tolerance must keep its aim while Dec is corrected.
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->model_id.store(128);
    st->ra_offset_counts.store(20);       // 1.5" RA, inside the 3" tolerance
    st->dec_offset_script[0].store(124);  // a systematic 9.6" Dec offset, cancelled by the aim correction
    st->dec_offset_script[1].store(124);
    st->dec_scripted.store(true);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE(driver->get_alignment_mode() == alpacacore::AlignmentMode::AltAz);

    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }));

    CHECK(st->goto_count.load() == 2);
    CHECK(st->nudge_starts.load() == 0);
    // RA was inside its tolerance, so the second GOTO aims at the same RA as the first.
    CHECK(st->commanded_ra[1].load() == st->commanded_ra[0].load());
    CHECK(dec_error_arcsec(*driver, kTargetDec) < 3.0);
    driver->set_connected(false);
}

// The failed `T` write leaves the handset at mode 0, and the poll publishes that mode in its frame, so Tracking reads
// false after the landing move. Falsified by: synscan_telescope_driver.cpp, drop the `frame.tracking_mode = ...` copy
// in the poll frame; Tracking then stays unknown and the case fails at the setup read, before the landing move.
TEST_CASE("SynScan GOTO landing - Tracking reads the halted mode after a failed RA landing restore (#1722)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    REQUIRE(driver->get_tracking());
    st->fail_t.store(true);

    CHECK_THROWS_AS(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }),
                    alpacacore::AlpacaException);
    CHECK_FALSE(driver->get_tracking());
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO landing - the settle time follows the last landing move once (#880)",
          "[synscan][telescope][goto-landing]") {
    struct Timing {
        Clock::duration until_last_move;
        Clock::duration after_last_move;
    };
    // One SlewToCoordinates that needs a landing move, with the given settle time, timed on the virtual clock.
    auto run = [](int settle_seconds) {
        alpacacore::test::FakeTaskClock clock;
        auto st = std::make_shared<LandingOffsetHandset>();
        st->attach(clock);
        alpacacore::test::FakeMountServer server(responder(st));
        REQUIRE(server.ok());
        auto driver = make_driver(server.port(), clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        use_fast_guide_rate(*driver);
        driver->set_slew_settle_time(settle_seconds);
        // As in virtual_slew_duration(): the status poll's own wait on the clock must not count as the slew being
        // parked, or each step taken while the slew is on the socket adds virtual time to what this case measures.
        alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
        REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(10)));
        const std::size_t parked = clock.waiter_count();  // the paused poll's period wait
        REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }, parked + 1));
        const auto returned = clock.now();
        REQUIRE(st->goto_count.load() == 1);
        REQUIRE(st->nudge_count.load() >= 1);
        const auto first = Clock::time_point(Clock::duration(st->first_goto_at.load()));
        const auto last_move = Clock::time_point(Clock::duration(st->last_nudge_stop_at.load()));
        driver->set_connected(false);
        return Timing{last_move - first, returned - last_move};
    };
    constexpr int kSettleSeconds = 3;
    const Timing none = run(0);
    const Timing settled = run(kSettleSeconds);
    const auto slack = std::chrono::milliseconds(1500);

    // The landing moves go out before any settle wait: no settle inside the landing...
    CHECK(settled.until_last_move < none.until_last_move + slack);
    // ...and exactly one settle period follows the last move (none: dropped; twice: doubled).
    CHECK(settled.after_last_move >= none.after_last_move + std::chrono::seconds(kSettleSeconds) - slack);
    CHECK(settled.after_last_move < none.after_last_move + std::chrono::seconds(kSettleSeconds) + slack);
}

TEST_CASE("SynScan GOTO landing - SlewToTarget refines the landing too (#880)", "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    driver->set_target_right_ascension(kTargetRa);
    driver->set_target_declination(kTargetDec);
    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_target(); }));

    CHECK(ra_error_arcsec(*driver, kTargetRa) < kConformUToleranceArcsec);
    CHECK(st->goto_count.load() == 1);
    CHECK(st->nudge_count.load() >= 1);
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO landing - SlewToTarget sends the target declination", "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    driver->set_target_right_ascension(kTargetRa);
    driver->set_target_declination(kTargetDec);
    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_target(); }));

    CHECK(st->goto_count.load() >= 1);
    const double commanded_dec = st->commanded_dec[0].load() * 360.0 / (kCountsMask + 1.0);
    CHECK(std::abs(commanded_dec - kTargetDec) < 0.01);
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO landing - async slew keeps Slewing true until the refinement lands (#880)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, kTargetDec));
    const auto deadline = Clock::now() + kRealLimit;
    while (driver->get_slewing() && Clock::now() < deadline) {
        step_virtual(clock);
    }
    REQUIRE_FALSE(driver->get_slewing());

    // Slewing fell only after the landing moves, so the landing is final.
    CHECK(st->goto_count.load() == 1);
    CHECK(st->nudge_count.load() >= 1);
    CHECK(ra_error_arcsec(*driver, kTargetRa) < kConformUToleranceArcsec);
    CHECK(dec_error_arcsec(*driver, kTargetDec) < kConformUToleranceArcsec);
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO landing - a landing that never converges is bounded and reported (#880)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    LandingWarnCounter counter;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ignore_nudges.store(true);  // the timed moves never take: the residual stays
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);

    // Reported as a WARN and the slew completes (#1027): the residual is the handset's, not a failed command.
    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }));
    CHECK(counter.warns.load() == 1);
    CHECK(st->goto_count.load() == 1);
    CHECK(st->nudge_count.load() == 3);  // one move per round, three rounds, no more
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO landing - a zero RA guide rate leaves a residual without starting a motor nudge",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    LandingWarnCounter counter;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->growing = true;  // the corrected GOTO lands another offset east, so a residual survives it
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_guide_rate_right_ascension(0.0);
    REQUIRE_NOTHROW(run_virtual_on_own_thread(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }));
    CHECK(st->goto_count.load() == 2);
    CHECK(st->nudge_starts.load() == 0);
    CHECK(counter.warns.load() == 1);
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO landing - an async landing that never converges is bounded and reported (#880)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    LandingWarnCounter counter;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ignore_nudges.store(true);  // the timed moves never take: the residual stays
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, kTargetDec));
    const auto deadline = Clock::now() + kRealLimit;
    bool slewing = true;
    while (slewing && Clock::now() < deadline) {
        // Reported as a WARN, not as a slew error on the next Slewing read (#1027).
        REQUIRE_NOTHROW(slewing = driver->get_slewing());
        step_virtual(clock);
    }
    CHECK_FALSE(slewing);
    CHECK(counter.warns.load() == 1);
    CHECK(st->goto_count.load() == 1);
    CHECK(st->nudge_count.load() == 3);
    driver->set_connected(false);
}

TEST_CASE("Fake SynScan landing handset - the same Dec motor command moves opposite ways across the pier",
          "[synscan][fake][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    const auto send = responder(st);
    const auto starting_dec = st->dec_raw.load();
    // P variable rate, Dec motor, direction 6, four quarter-arcseconds per second.
    const std::string north_on_east{'P', 3, 17, 6, 0, 4, 0, 0};
    const std::string stop{'P', 3, 17, 6, 0, 0, 0, 0};
    CHECK(send("p") == "E#");
    REQUIRE(send(north_on_east) == "#");
    clock.advance(std::chrono::seconds(1));
    REQUIRE(send(stop) == "#");
    CHECK(st->dec_raw.load() == starting_dec + static_cast<uint32_t>(std::lround(kCountsPerArcsec)));

    st->pointing_state.store('W');
    CHECK(send("p") == "W#");
    REQUIRE(send(north_on_east) == "#");
    clock.advance(std::chrono::seconds(1));
    REQUIRE(send(stop) == "#");
    CHECK(st->dec_raw.load() == starting_dec);
}

TEST_CASE("SynScan GOTO landing - Dec scatter of the GOTO is removed by a timed move, never another GOTO (#1027)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    LandingWarnCounter counter;
    auto st = std::make_shared<LandingOffsetHandset>();
    SECTION("handset reports east") { st->pointing_state.store('E'); }
    SECTION("handset reports west") { st->pointing_state.store('W'); }
    st->attach(clock);
    script_rig_dec_scatter(*st);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);

    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }));

    CHECK(st->goto_count.load() == 1);  // a short Dec re-GOTO would land anywhere within 16"
    CHECK(ra_error_arcsec(*driver, kTargetRa) < 3.0);
    CHECK(dec_error_arcsec(*driver, kTargetDec) < 3.0);
    CHECK(counter.warns.load() == 0);
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO landing - async Dec scatter of the GOTO is removed by a timed move, never another GOTO (#1027)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    LandingWarnCounter counter;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    script_rig_dec_scatter(*st);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, kTargetDec));
    const auto deadline = Clock::now() + kRealLimit;
    bool slewing = true;
    while (slewing && Clock::now() < deadline) {
        REQUIRE_NOTHROW(slewing = driver->get_slewing());
        step_virtual(clock);
    }
    CHECK_FALSE(slewing);
    CHECK(st->goto_count.load() == 1);
    CHECK(dec_error_arcsec(*driver, kTargetDec) < 3.0);
    CHECK(counter.warns.load() == 0);
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO landing - an interrupted or shifted handset tick still anchors right ascension",
          "[synscan][telescope][goto-landing]") {
    using namespace std::chrono_literals;
    const bool tick_stops = GENERATE(false, true);
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_counts = 0;  // isolate readback phase from a physical landing offset
    auto reply = responder(st);
    int reads_after_goto = 0;
    Clock::time_point hunt_start{};
    std::atomic<bool> changed{false};
    std::atomic<bool> script_active{true};
    alpacacore::test::FakeMountServer server([&](const std::string& command) {
        if (command == "e" && st->goto_count.load() && script_active.load()) {
            if (++reads_after_goto == 2) {  // the first read publishes the end of the slew
                hunt_start = clock.now();
                st->sawtooth_epoch = (hunt_start - 800ms).time_since_epoch().count();
                st->sawtooth = true;  // the first tick is 200 ms into the hunt
            }
            if (reads_after_goto > 2 && !changed) {
                const auto elapsed = clock.now() - hunt_start;
                if (tick_stops && elapsed >= 500ms) {
                    st->sawtooth = false;  // one jump, then steady readings until the hunt's budget ends
                    changed = true;
                } else if (!tick_stops && elapsed >= 1650ms) {
                    st->sawtooth_epoch.fetch_add(Clock::duration(350ms).count());
                    changed = true;  // the third jump occurs 350 ms later than the first two predict
                }
            }
        }
        return reply(command);
    });
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); });
    script_active = false;
    REQUIRE(changed.load());
    CHECK(st->goto_count.load() == 1);
    CHECK(st->nudge_starts.load() == 0);
    if (tick_stops) CHECK(clock.now() - hunt_start >= 3400ms);
    st->sawtooth = true;
    advance_to_sawtooth_phase(clock, *st, 0.6);
    alpacacore::vendor::synscan::poll_status_now_for_testing(*driver);
    CHECK(ra_error_arcsec(*driver, kTargetRa) < 1.5);
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO landing - RightAscension is corrected for the handset's one-second readback sawtooth (#1030)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_counts.store(165);  // 12.7": the EQM-35 Pro's per-GOTO east landing offset, read at the tick
    st->sawtooth_epoch.store(st->now().time_since_epoch().count());
    st->sawtooth.store(true);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    use_fast_guide_rate(*driver);
    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }));
    CHECK(st->goto_count.load() == 1);

    // Each sample is a fresh handset read (the position cache lasts 2 s) at a chosen phase of the handset's second;
    // uncorrected, the phase-0.9 read is 13.5" low and the three spread by 11".
    for (const double phase : {0.15, 0.5, 0.9}) {
        advance_idle(clock, std::chrono::milliseconds(2100));
        advance_to_sawtooth_phase(clock, *st, phase);
        INFO("phase " << phase);
        CHECK(ra_error_arcsec(*driver, kTargetRa) < 3.0);
    }
    CHECK(dec_error_arcsec(*driver, kTargetDec) < kConformUToleranceArcsec);
    driver->set_connected(false);
}

// Reads RightAscension at phase 0.9 of the fake's second, on a fresh handset read (past the 2 s position cache).
double ra_error_at_phase_09(alpacacore::test::FakeTaskClock& clock, alpacacore::TelescopeDriver& driver,
                            const LandingOffsetHandset& st) {
    advance_idle(clock, std::chrono::milliseconds(2100));
    advance_to_sawtooth_phase(clock, st, 0.9);
    return ra_error_arcsec(driver, kTargetRa);
}

TEST_CASE("Fake SynScan landing handset - Sync assigns both coordinates without starting a GOTO",
          "[synscan][telescope][fake][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    const auto send = responder(st);
    CHECK(send("s12345600,65432100") == "#");
    CHECK(send("e") == "12345600,65432100#");
    CHECK(st->goto_count.load() == 0);
}

TEST_CASE("SynScan GOTO landing - Sync moves the RA reference used on either side of a handset tick",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->sawtooth_epoch.store(st->now().time_since_epoch().count());
    st->sawtooth.store(true);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); });

    constexpr double synced_ra = kTargetRa + 1.0 / 60.0;
    driver->sync_to_coordinates(synced_ra, kTargetDec);
    // The sync write-through lasts ten seconds. After it expires, a fresh sample uses the new top of the RA ramp.
    advance_idle(clock, std::chrono::milliseconds(10500));
    const auto epoch = st->sawtooth_epoch.load();
    for (const auto& [shift_ms, phase] : {std::pair{150, 0.96}, std::pair{-150, 0.04}}) {
        st->sawtooth_epoch.store(epoch + Clock::duration(std::chrono::milliseconds(shift_ms)).count());
        advance_to_sawtooth_phase(clock, *st, phase);
        CHECK(ra_error_arcsec(*driver, synced_ra) < 5.0);
    }
    CHECK(st->goto_count.load() == 1);
    driver->set_connected(false);
}

// With tracking off an AbortSlew restores no tracking mode, so it is no regime change: the side of the tick the
// landing anchored still decides a read next to a shifted tick.
TEST_CASE("SynScan GOTO landing - an AbortSlew with tracking off keeps the sawtooth anchor (#1030)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_counts.store(0);
    st->sawtooth_epoch.store(st->now().time_since_epoch().count());
    st->sawtooth.store(true);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); });
    st->tracking_mode.store(0);     // tracking stopped at the keypad: AbortSlew reads it and has no mode to restore
    st->ignore_nudges.store(true);  // the RA stop must not make the fake drift: the anchor is judged to 0.5"
    REQUIRE_NOTHROW(driver->abort_slew());

    const auto epoch = st->sawtooth_epoch.load();
    for (const auto& [shift_ms, phase] : {std::pair{150, 0.96}, std::pair{-150, 0.04}}) {
        st->sawtooth_epoch.store(epoch + Clock::duration(std::chrono::milliseconds(shift_ms)).count());
        advance_idle(clock, std::chrono::milliseconds(2100));
        advance_to_sawtooth_phase(clock, *st, phase);
        CHECK(ra_error_arcsec(*driver, kTargetRa) < 5.0);
    }
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO landing - a tracking write, a time write and a reconnect drop the sawtooth anchor (#1030)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_counts.store(165);
    st->sawtooth_epoch.store(st->now().time_since_epoch().count());
    st->sawtooth.store(true);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    // Uncorrected, a phase-0.9 read is 0.9 s of RA (13.5") low; corrected it is within 3".
    constexpr double kRawPhase09Arcsec = 8.0;

    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }));
    CHECK(ra_error_at_phase_09(clock, *driver, *st) < 3.0);
    driver->set_tracking(true);  // a T write, the same mode: the handset's regime may have changed
    CHECK(ra_error_at_phase_09(clock, *driver, *st) > kRawPhase09Arcsec);

    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }));  // re-anchors
    CHECK(ra_error_at_phase_09(clock, *driver, *st) < 3.0);
    driver->set_utc_date(std::chrono::system_clock::now());  // an H write resets the handset's clock
    CHECK(ra_error_at_phase_09(clock, *driver, *st) > kRawPhase09Arcsec);

    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }));
    CHECK(ra_error_at_phase_09(clock, *driver, *st) < 3.0);
    driver->set_connected(false);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    CHECK(ra_error_at_phase_09(clock, *driver, *st) > kRawPhase09Arcsec);
    driver->set_connected(false);
}

// The Park's tracking stop is the regime change: the RA it publishes afterwards is the plain read, not one corrected by
// the anchor of the slew before it.
TEST_CASE("SynScan GOTO landing - a Park tracking stop drops the sawtooth anchor (#1030)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_counts.store(0);
    st->sawtooth_epoch.store(st->now().time_since_epoch().count());
    st->sawtooth.store(true);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    // Uncorrected, a phase-0.9 read is 0.9 s of RA (13.5") low; corrected it is within 3".
    constexpr double kRawPhase09Arcsec = 8.0;

    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }));
    CHECK(ra_error_at_phase_09(clock, *driver, *st) < 3.0);
    driver->set_park();
    driver->park();
    const auto deadline = Clock::now() + kRealLimit;
    while (!alpacacore::test::park_done(*driver) && Clock::now() < deadline) {
        step_virtual(clock);
    }
    REQUIRE(driver->get_at_park());
    // The handset's RA now (it drifts east once tracking stops) against what the driver reads at phase 0.9.
    advance_idle(clock, std::chrono::milliseconds(2100));
    advance_to_sawtooth_phase(clock, *st, 0.9);
    alpacacore::vendor::synscan::poll_status_now_for_testing(*driver);
    const double handset_ra = st->ra_now() * 24.0 / 16777216.0;
    CHECK(std::abs(driver->get_right_ascension() - handset_ra) * 15.0 * 3600.0 > kRawPhase09Arcsec);
    driver->set_connected(false);
}

// An unconfirmed GOTO is stopped and its tracking restored, and the RA stop moved the mount by an unknown amount: the
// anchor of the landing before it is dropped, so it cannot pull the next read a second off a mount that moved a second.
TEST_CASE("SynScan GOTO landing - the tracking restore of an unconfirmed GOTO drops the sawtooth anchor (#1030)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_counts.store(0);
    st->sawtooth_epoch.store(st->now().time_since_epoch().count());
    st->sawtooth.store(true);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);

    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }));
    CHECK(ra_error_at_phase_09(clock, *driver, *st) < 3.0);
    st->unstarted.store(true);
    driver->slew_to_coordinates_async(kTargetRa + 0.5, kTargetDec);
    const auto real_deadline = Clock::now() + kRealLimit;
    while (st->goto_count.load() < 2 && Clock::now() < real_deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    REQUIRE(st->goto_count.load() == 2);
    const auto slewing = [&] {
        try {
            return driver->get_slewing();
        } catch (const alpacacore::AlpacaException&) {  // the kept "never started" error: the slew is over
            return false;
        }
    };
    while (slewing() && Clock::now() < real_deadline) {
        step_virtual(clock);
    }
    REQUIRE_FALSE(slewing());
    // The stop left the mount one second of RA from where the landing anchored it.
    st->move_ra(static_cast<uint32_t>(std::lround(kCountsPerSecondOfRa)));
    advance_idle(clock, std::chrono::milliseconds(2100));
    advance_to_sawtooth_phase(clock, *st, 0.5);
    alpacacore::vendor::synscan::poll_status_now_for_testing(*driver);
    const double handset_ra = st->ra_now() * 24.0 / 16777216.0;
    CHECK(std::abs(driver->get_right_ascension() - handset_ra) * 15.0 * 3600.0 < 3.0);
    driver->set_connected(false);
}

// A handset without the sawtooth: the first landing spends the hunt's 1.3 s first-jump budget. On the fake clock a
// handset reply costs no virtual time and only the 50 ms hunt interval advances it, so that is about 27 reads; a
// later landing on the same connection reads once (#1107). Callers check >= 4 reads for a hunt and < 4 for a skipped
// one, which holds with wide margin on both sides. Returns the reads a landing took.
int landing_reads(alpacacore::test::FakeTaskClock& clock, alpacacore::TelescopeDriver& driver,
                  LandingOffsetHandset& st) {
    const int before = st.position_reads.load();
    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver.slew_to_coordinates(kTargetRa, kTargetDec); }));
    return st.position_reads.load() - before;
}

TEST_CASE("SynScan GOTO landing - a handset without the sawtooth is hunted once per connection (#1107)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_counts.store(0);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    // landing_reads() counts the hunt's reads: the status poll (one `e` per virtual second, through the reconnect
    // below too) would add about a dozen to a skipped landing.
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    constexpr int kHuntReads = 4;

    CHECK(landing_reads(clock, *driver, *st) >= kHuntReads);
    CHECK(landing_reads(clock, *driver, *st) < kHuntReads);  // skipped
    CHECK(landing_reads(clock, *driver, *st) < kHuntReads);

    driver->set_tracking(true);  // a tracking write drops the flag
    CHECK(landing_reads(clock, *driver, *st) >= kHuntReads);
    CHECK(landing_reads(clock, *driver, *st) < kHuntReads);

    driver->set_utc_date(std::chrono::system_clock::now());  // so does a time write
    CHECK(landing_reads(clock, *driver, *st) >= kHuntReads);
    CHECK(landing_reads(clock, *driver, *st) < kHuntReads);

    driver->set_connected(false);  // and a reconnect
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    CHECK(landing_reads(clock, *driver, *st) >= kHuntReads);
    CHECK(landing_reads(clock, *driver, *st) < kHuntReads);
    driver->set_connected(false);
}

namespace {

// A slew to the target whose landing hunt sees the handset's first tick `first_tick` after the hunt's first read, with
// the status poll paused so only the hunt reads. The handset lands `landed_east_counts` of RA east of the aim, and each
// hunt read takes `read_latency` of virtual time. Returns how long the hunt took and how many motion starts (landing
// moves) the landing made.
struct HuntRun {
    std::chrono::milliseconds hunted{0};
    int nudge_starts = 0;
};

HuntRun run_landing_hunt(std::chrono::milliseconds first_tick, int32_t landed_east_counts,
                         std::chrono::milliseconds read_latency = std::chrono::milliseconds(0)) {
    using namespace std::chrono_literals;
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_counts = static_cast<uint32_t>(landed_east_counts) & kCountsMask;
    auto reply = responder(st);
    int reads_after_goto = 0;
    Clock::time_point hunt_start{};
    alpacacore::test::FakeMountServer server([&](const std::string& command) {
        if (command == "e" && st->goto_count.load() && ++reads_after_goto >= 2) {  // the hunt's reads
            if (reads_after_goto == 2) {
                hunt_start = clock.now();
                st->sawtooth_epoch = (hunt_start + first_tick - 1s).time_since_epoch().count();
                st->sawtooth = true;
            }
            clock.advance(read_latency);
        }
        return reply(command);
    });
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); });
    HuntRun run;
    run.hunted = std::chrono::duration_cast<std::chrono::milliseconds>(clock.now() - hunt_start);
    run.nudge_starts = st->nudge_starts.load();
    driver->set_connected(false);
    return run;
}

}  // namespace

// The hunt stops at its third jump, about two seconds after the first, not at a fourth a second later.
TEST_CASE("SynScan GOTO landing - the tick hunt ends at its third jump", "[synscan][telescope][goto-landing]") {
    const auto run = run_landing_hunt(std::chrono::milliseconds(200), 0);
    CHECK(run.hunted >= std::chrono::milliseconds(2000));
    CHECK(run.hunted < std::chrono::milliseconds(2600));
}

// The hunt's RA is the read plus the time since the tick: a read 25 ms after the tick (the middle of the 50 ms read
// bracket) puts the landing 2.86 arcsec from the aim, inside the 3 arcsec tolerance. A top that leaves out that
// time, or takes it off, reads 3.2 arcsec or more and the landing makes a move it does not need.
TEST_CASE("SynScan GOTO landing - the hunt adds the time since the tick to the RA it reads",
          "[synscan][telescope][goto-landing]") {
    const auto run = run_landing_hunt(std::chrono::milliseconds(225), -37);
    CHECK(run.nudge_starts == 0);
}

// Reads that land at a different phase of the handset's second each second (a 37 ms exchange on top of the 50 ms
// interval): the hunt keeps the tick bracket every jump shares, which is 1 ms wide here, not the newest alone, which
// is 87 ms wide and puts the tick 44 ms off. Over the 2.78 arcsec landing that 0.65 arcsec decides a landing move.
TEST_CASE("SynScan GOTO landing - the hunt intersects the tick brackets of its jumps",
          "[synscan][telescope][goto-landing]") {
    const auto run = run_landing_hunt(std::chrono::milliseconds(995), 36, std::chrono::milliseconds(37));
    CHECK(run.nudge_starts == 0);
}

// A Disconnect that has raised closing_ but has not yet cancelled the slew body: the hunt, waking from its interval
// wait, sends no further read.
TEST_CASE("SynScan GOTO landing - a hunt that wakes into a closing disconnect sends no further read",
          "[synscan][telescope][goto-landing][send-fault]") {
    using namespace std::chrono_literals;
    using SynScanSendFault = alpacacore::test::SendFaultGuard<alpacacore::vendor::synscan::SynScanProtocolWrapper>;
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_counts = 0;
    st->sawtooth_epoch.store(st->now().time_since_epoch().count());
    st->sawtooth.store(true);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, 10s));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    std::atomic<std::thread::id> body{};
    alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set([&](std::function<void()> fn) {
        return std::thread([&, fn = std::move(fn)] {
            body = std::this_thread::get_id();
            fn();
        });
    });
    std::atomic<bool> closing{false};
    std::atomic<int> reads_after_closing{0};
    SynScanSendFault observe(EHOSTUNREACH, [&](const std::string& command) {
        if (closing.load() && command == "e") reads_after_closing.fetch_add(1);
        return false;
    });
    observe.arm();
    alpacacore::test::Latch hold;
    alpacacore::vendor::synscan::seams_for_testing(*driver).closing.set([&] {
        closing = true;
        hold.block();  // the teardown has not cancelled the slew body yet
    });
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, kTargetDec));
    // Step until the hunt is under way (its reads past the GOTO's end measurement) and parked in its interval wait.
    const auto deadline = Clock::now() + kRealLimit;
    while ((st->position_reads.load() < 8 || !clock.wait_for_waiter_thread(body.load(), 20ms)) &&
           Clock::now() < deadline) {
        if (clock.wait_for_waiter_thread(body.load(), 20ms)) {
            clock.advance(kVirtualStep);
            clock.wait_for_woken_settled(2s);
        }
    }
    REQUIRE(st->position_reads.load() >= 8);
    std::atomic<bool> disconnected{false};
    std::thread closer([&] {
        driver->set_connected(false);
        disconnected = true;
    });
    const auto closing_by = Clock::now() + 5s;
    while (!closing.load() && Clock::now() < closing_by) {
        std::this_thread::sleep_for(1ms);
    }
    REQUIRE(closing.load());
    clock.advance(100ms);  // the hunt wakes from its 50 ms wait, with closing raised and the body still running
    std::this_thread::sleep_for(300ms);
    CHECK(reads_after_closing.load() == 0);
    hold.release();
    release_until(clock, disconnected);
    closer.join();
    alpacacore::vendor::synscan::seams_for_testing(*driver).closing.set({});
}

TEST_CASE("SynScan GOTO landing - AbortSlew during a refinement pass stops it (#880)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    st->ra_offset_counts.store(150);  // 11.6", within reach of an 8 s move at 2"/s, which takes 4 s
    driver->set_guide_rate(alpacacore::GuideRate{2.0 / 3600.0, 2.0 / 3600.0});

    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, kTargetDec));
    const auto deadline = Clock::now() + kRealLimit;
    while (st->nudge_starts.load() < 1 && Clock::now() < deadline) {
        step_virtual(clock);
    }
    REQUIRE(st->nudge_starts.load() == 1);  // the landing move is under way

    // The abort verifies its stop on the task clock (#2412), so virtual time steps under it; it returns well before
    // the move's remaining 4 s would have run out.
    const auto abort_started = clock.now();
    // Stepped only while the abort's own thread waits on the clock, so no step lands before it starts or while it is
    // on the socket.
    REQUIRE_NOTHROW(alpacacore::test::abort_slew_stepping(clock, *driver));
    CHECK(clock.now() - abort_started < std::chrono::milliseconds(1500));  // not the move's remaining 4 s
    advance_until_abort_verified(clock, *driver);
    CHECK_FALSE(driver->get_slewing());
    CHECK(st->nudge_count.load() == 1);  // the move was stopped at once, not after its 4 s
    CHECK(st->goto_count.load() == 1);
    driver->set_connected(false);
}

// A synchronous slew's landing nudge waits on the task clock, so a test drives it in virtual time. The caller
// runs on its own thread; the test parks it inside the nudge, aborts, and reads the clock, not the wall.
TEST_CASE(
    "SynScan GOTO landing - AbortSlew during a synchronous slew's landing nudge returns the caller at once (#1108)",
    "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);  // the handset's GOTO timer runs on the same virtual clock the driver waits on
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = alpacacore::vendor::synscan::create_synscan_telescope_with_site(
        0, endpoint(server.port()), alpacacore::vendor::synscan::SynScanVersion::V4, std::nullopt, std::nullopt,
        std::nullopt, std::nullopt, alpacacore::vendor::synscan::SynScanAlignmentSetting::Auto, clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    st->ra_offset_counts.store(150);  // 11.6", a 4 s move at 2"/s
    driver->set_guide_rate(alpacacore::GuideRate{2.0 / 3600.0, 2.0 / 3600.0});

    std::atomic<bool> returned{false};
    std::thread caller([&] {
        try {
            driver->slew_to_coordinates(kTargetRa, kTargetDec);
        } catch (const std::exception&) {
        }
        returned.store(true);
    });
    ScopedJoin caller_join{caller, [&] { release_until(clock, returned); }};
    // Advance virtual time until the landing move is under way, from the caller's first wait on.
    CHECK(alpacacore::test::wait_for_caller(clock, caller.get_id(), [&] { return returned.load(); }));
    const auto deadline = Clock::now() + std::chrono::seconds(30);
    while (st->nudge_starts.load() < 1 && Clock::now() < deadline) {
        clock.wait_for_waiters(1, std::chrono::milliseconds(100));
        if (st->nudge_starts.load() >= 1) break;
        clock.advance(std::chrono::milliseconds(250));
        clock.wait_for_woken_settled(std::chrono::seconds(2));
    }
    REQUIRE(st->nudge_starts.load() == 1);
    REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));  // the caller is parked in the nudge wait
    const auto parked_at = clock.now();

    // AbortSlew's claim wakes the caller at once; AbortSlew itself then verifies its stop on the task clock (#2412), so
    // it runs on its own thread and is stepped only after the caller's return was checked with the clock standing.
    std::atomic<bool> aborted{false};
    std::atomic<bool> abort_threw{false};
    std::thread aborter([&] {
        try {
            driver->abort_slew();
        } catch (...) {
            abort_threw.store(true);
        }
        aborted.store(true);
    });
    const auto join_deadline = Clock::now() + std::chrono::seconds(5);
    while (!returned.load() && Clock::now() < join_deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    CHECK(returned.load());  // without the fix the caller sleeps out the 4 s of virtual time, which never comes
    CHECK(clock.now() - parked_at < std::chrono::milliseconds(500));
    clock.drain_until([&] { return aborted.load() && returned.load(); }, std::chrono::milliseconds(50),
                      std::chrono::seconds(60));
    aborter.join();
    CHECK_FALSE(abort_threw.load());
    caller.join();
    CHECK(st->nudge_count.load() == 1);  // AbortSlew stopped the move; the woken nudge did not stop it again
    driver->set_connected(false);
}

// A claim alone, with no stop, wakes the synchronous landing move too: a MoveAxis that takes over the axis ends the
// slew caller's wait at once, with virtual time standing still.
TEST_CASE("SynScan GOTO landing - a MoveAxis claim ends the landing move wait of a synchronous slew at once",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_counts.store(150);  // 11.6", a 4 s move at 2"/s
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_guide_rate(alpacacore::GuideRate{2.0 / 3600.0, 2.0 / 3600.0});

    std::atomic<bool> returned{false};
    std::thread caller([&] {
        try {
            driver->slew_to_coordinates(kTargetRa, kTargetDec);
        } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): superseded by the MoveAxis
        }
        returned.store(true);
    });
    std::atomic<bool> moved{false};
    std::thread mover;
    ScopedJoin caller_join{caller, [&] { release_until(clock, returned); }};
    ScopedJoin mover_join{mover, [&] { release_until(clock, moved); }};
    CHECK(alpacacore::test::wait_for_caller(clock, caller.get_id(), [&] { return returned.load(); }));
    const auto deadline = Clock::now() + std::chrono::seconds(30);
    while (st->nudge_starts.load() < 1 && Clock::now() < deadline) {
        clock.wait_for_waiters(1, std::chrono::milliseconds(100));
        if (st->nudge_starts.load() >= 1) break;
        clock.advance(std::chrono::milliseconds(250));
        clock.wait_for_woken_settled(std::chrono::seconds(2));
    }
    REQUIRE(st->nudge_starts.load() == 1);
    REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(5)));  // the caller is parked in the nudge wait

    mover = std::thread([&] {
        try {
            driver->move_axis(0, 0.1);
        } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): only the caller's wake is under test
        }
        moved.store(true);
    });
    const auto join_deadline = Clock::now() + std::chrono::seconds(5);
    while (!returned.load() && Clock::now() < join_deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    CHECK(returned.load());  // without the wake the caller sleeps out the 4 s of virtual time, which never comes
    release_until(clock, moved);
    release_until(clock, returned);
    mover.join();
    caller.join();
    driver->set_connected(false);
}

namespace {

// A Dec landing move's commands: `P` variable rate (3) on the Dec motor (17); a zero rate is a stop.
bool is_dec_rate(const std::string& command) {
    return command.size() >= 8 && command[0] == 'P' && command[1] == 3 && command[2] == 17;
}
bool is_dec_rate_stop(const std::string& command) { return is_dec_rate(command) && command[4] == 0 && command[5] == 0; }
// Any Dec stop: the variable-rate one, or AbortSlew's fixed-rate one (2).
bool is_dec_stop(const std::string& command) {
    return is_dec_rate_stop(command) ||
           (command.size() >= 8 && command[0] == 'P' && command[1] == 2 && command[2] == 17 && command[4] == 0);
}

// An RA landing move uses a variable rate (3) on the RA motor (16).
bool is_ra_rate(const std::string& command) {
    return command.size() >= 8 && command[0] == 'P' && command[1] == 3 && command[2] == 16;
}
bool is_ra_rate_start(const std::string& command) {
    return is_ra_rate(command) && (command[4] != 0 || command[5] != 0);
}

// An async slew whose landing ends with one long Dec move (11.6" at 2"/s, about 6 s), started and not yet stopped.
// The landing move keeps the wire turn from its start to its stop (decision 0006, "Claim"); a newer initiator that
// claims wakes the move wait at once, so it waits for the move's stop exchange, not for the move.
struct LongDecNudge {
    alpacacore::test::FakeTaskClock clock;
    std::shared_ptr<LandingOffsetHandset> st = std::make_shared<LandingOffsetHandset>();
    std::unique_ptr<alpacacore::test::FakeMountServer> server;
    std::unique_ptr<alpacacore::TelescopeDriver> driver;
    std::size_t nudge_start = 0;  // the move's start in the wire log
    // `slew` starts the slew and returns: SlewToCoordinatesAsync, or a blocking one the case runs on its own thread.
    // The default is its own constructor: GCC 13 rejects a Catch2 macro in a default argument.
    LongDecNudge()
        : LongDecNudge([](alpacacore::TelescopeDriver& d) {
              REQUIRE_NOTHROW(d.slew_to_coordinates_async(kTargetRa, kTargetDec));
          }) {}
    explicit LongDecNudge(const std::function<void(alpacacore::TelescopeDriver&)>& slew) {
        st->attach(clock);
        st->ra_offset_counts.store(0);        // RA lands on target
        st->dec_offset_script[0].store(150);  // Dec lands 11.6" off: inside a timed move's reach
        st->dec_scripted.store(true);
        server = std::make_unique<alpacacore::test::FakeMountServer>(responder(st));
        REQUIRE(server->ok());
        driver = make_driver(server->port(), clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        driver->set_guide_rate(alpacacore::GuideRate{2.0 / 3600.0, 2.0 / 3600.0});
        slew(*driver);
        const auto deadline = Clock::now() + kRealLimit;
        while (st->nudge_starts.load() < 1 && Clock::now() < deadline) {
            step_virtual(clock);
        }
        REQUIRE(st->nudge_starts.load() == 1);
        const auto wire = st->wire_log();
        const auto start = std::find_if(wire.begin(), wire.end(), [](const auto& command) {
            return is_dec_rate(command) && !is_dec_rate_stop(command);
        });
        REQUIRE(start != wire.end());
        nudge_start = static_cast<std::size_t>(start - wire.begin());
    }

    // Runs `initiator` on its own thread with virtual time standing still, so the move's remaining seconds never
    // come: an initiator that waited for them would not return. Returns its real-time latency in ms (-1: it did not
    // return within 3 s), then releases it so the thread can join.
    long time_initiator(const std::function<void()>& initiator) {
        std::promise<void> done;
        auto returned = done.get_future();
        std::atomic<long> took_ms{-1};
        std::thread caller([&] {
            const auto t0 = Clock::now();
            try {
                initiator();
                took_ms.store(static_cast<long>(
                    std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t0).count()));
                done.set_value();
            } catch (...) {
                done.set_exception(std::current_exception());
            }
        });
        const bool in_time = returned.wait_for(std::chrono::seconds(3)) == std::future_status::ready;
        while (returned.wait_for(std::chrono::milliseconds(5)) != std::future_status::ready) {
            clock.advance(std::chrono::seconds(10));  // release the initiator so the thread can join
        }
        caller.join();
        CHECK_NOTHROW(returned.get());
        std::printf("initiator during a landing move returned after %ld ms\n", took_ms.load());
        std::fflush(stdout);
        return in_time ? took_ms.load() : -1;
    }
};

// An async slew, with tracking on (mode 2), whose landing ends with one long RA move (11.6" at 2"/s), started and not
// yet stopped.
struct LongRaNudge {
    alpacacore::test::FakeTaskClock clock;
    std::shared_ptr<LandingOffsetHandset> st = std::make_shared<LandingOffsetHandset>();
    alpacacore::test::FakeMountServer server{responder(st)};
    std::unique_ptr<alpacacore::TelescopeDriver> driver;
    LongRaNudge() {
        st->attach(clock);
        st->ra_offset_counts.store(150);
        REQUIRE(server.ok());
        driver = make_driver(server.port(), clock, 200);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        REQUIRE_NOTHROW(driver->set_tracking(true));
        driver->set_guide_rate(alpacacore::GuideRate{2.0 / 3600.0, 2.0 / 3600.0});
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, kTargetDec));
        const auto deadline = Clock::now() + kRealLimit;
        while (st->nudge_starts.load() < 1 && Clock::now() < deadline) {
            step_virtual(clock);
        }
        REQUIRE(st->nudge_starts.load() == 1);
    }
};

// One stop exchange plus a margin, with the fake's instant answers.
constexpr long kWaiterBoundMs = 500;

}  // namespace

namespace {

using SynScanSendFault = alpacacore::test::SendFaultGuard<alpacacore::vendor::synscan::SynScanProtocolWrapper>;

// Steps virtual time until the running slew fails, and returns why.
std::string slew_failure(alpacacore::test::FakeTaskClock& clock, alpacacore::TelescopeDriver& driver) {
    std::string message;
    const auto deadline = Clock::now() + kRealLimit;
    while (message.empty() && Clock::now() < deadline) {
        try {
            (void)driver.get_slewing();
            step_virtual(clock);
        } catch (const alpacacore::AlpacaException& e) {
            message = e.what();
        }
    }
    return message;
}

// The cap stops a Dec axis whose landing move may still run: a rate-0 the handset receives, beyond `before`.
bool capped_dec_stop(LongDecNudge& n, std::ptrdiff_t before) {
    return alpacacore::test::step_until(n.clock,
                                        [&] {
                                            const auto wire = n.st->wire_log();
                                            return std::count_if(wire.begin(), wire.end(), is_dec_rate_stop) > before;
                                        },
                                        {.limit = std::chrono::seconds(70)});
}

}  // namespace

// The landing move's stop is tried three times: a Dec stop that never goes out fails the slew after exactly three.
// The axis then still runs, so it is capped as a MoveAxis is (#3921).
TEST_CASE("SynScan GOTO landing - a landing move whose stop never goes out is tried three times then fails the slew",
          "[synscan][initiator-supersede][goto-landing][send-fault]") {
    LongDecNudge n;
    SynScanSendFault fault(EHOSTUNREACH, is_dec_rate_stop);
    fault.arm();
    CHECK(slew_failure(n.clock, *n.driver).find("Landing move stop failed on axis 1") != std::string::npos);
    CHECK(fault.failed() == 3);
    fault.disarm();
    CHECK(capped_dec_stop(n, 0));
    CHECK(n.st->axis_counts_per_s[1].load() == 0.0);
    n.driver->set_connected(false);
}

// #4194: the same failed Dec stop leaves the landing move running through the time limit and all three retries.
TEST_CASE("SynScan GOTO landing - Slewing keeps the landing failure before the unverified MoveAxis stop",
          "[synscan][goto-landing][send-fault][4194]") {
    LongDecNudge n;
    SynScanSendFault fault(EHOSTUNREACH, is_dec_rate_stop);
    fault.arm();
    const auto first = slew_failure(n.clock, *n.driver);
    REQUIRE(first.find("Landing move stop failed on axis 1") != std::string::npos);
    std::string message;
    const auto stop_failed = [&] {
        return alpacacore::test::error_code_of([&] { (void)n.driver->get_slewing(); }, &message) ==
                   alpacacore::AlpacaError::DriverException &&
               message.find(alpacacore::util::kStopNotVerifiedText) != std::string::npos;
    };
    REQUIRE(alpacacore::test::step_until(n.clock, stop_failed, {.limit = std::chrono::seconds(70)}));
    CHECK(message == first + "; MoveAxis on axis 1 ran 60 s, the longest allowed; the stop failed: " +
                         alpacacore::util::kStopNotVerifiedText);
    fault.disarm();
    n.driver->set_connected(false);
}

// A start that failed may still have reached the handset (only its reply lost), so the axis is capped too (#3921).
TEST_CASE("SynScan GOTO landing - a landing move whose start fails is stopped by the cap",
          "[synscan][goto-landing][send-fault]") {
    LongDecNudge n;
    REQUIRE(alpacacore::test::step_until(n.clock, [&] { return !n.driver->get_slewing(); }));
    const auto wire = n.st->wire_log();
    const auto stops = std::count_if(wire.begin(), wire.end(), is_dec_rate_stop);
    n.st->dec_offset_script[1].store(150);  // the second GOTO needs a landing move as well
    SynScanSendFault fault(EHOSTUNREACH, [](const auto& c) { return is_dec_rate(c) && !is_dec_rate_stop(c); });
    fault.arm();
    REQUIRE_NOTHROW(n.driver->slew_to_coordinates_async(kTargetRa, kTargetDec));
    CHECK_FALSE(slew_failure(n.clock, *n.driver).empty());
    REQUIRE(fault.failed() >= 1);
    fault.disarm();
    CHECK(capped_dec_stop(n, stops));
    n.driver->set_connected(false);
}

// The stop of an RA landing move goes unanswered, and the handset is then silent until the link is lost: the next
// Connect stops the mount before its handshake (#3921).
TEST_CASE("SynScan GOTO landing - a landing move the link loss left running is stopped by the next Connect",
          "[synscan][goto-landing][link-lost]") {
    LongRaNudge n;
    auto& clock = n.clock;
    auto& st = n.st;
    auto& driver = n.driver;

    st->fail_t.store(true);  // the move's stop, the tracking restore, never lands
    CHECK(slew_failure(clock, *driver).find("Landing move stop failed on axis 0") != std::string::npos);
    REQUIRE(driver->get_connected());  // the stop failed on a link still up
    st->mute.store(true);
    REQUIRE(alpacacore::test::step_until(clock, [&] { return !driver->get_connected(); }));
    st->mute.store(false);
    st->fail_t.store(false);
    const auto before = static_cast<std::ptrdiff_t>(st->wire_log().size());
    alpacacore::test::call_stepping(clock, [&] { driver->set_connected(true); });  // the relink stop is verified
    REQUIRE(driver->get_connected());

    const auto wire = st->wire_log();
    const auto handshake = std::find_if(wire.begin() + before, wire.end(), [](const auto& c) { return c[0] == 'V'; });
    REQUIRE(handshake != wire.end());
    // The relink's RA stop is the fixed-rate one (2), rate 0.
    CHECK(std::any_of(wire.begin() + before, handshake, [](const auto& c) {
        return c.size() >= 8 && c[0] == 'P' && c[1] == 2 && c[2] == 16 && c[4] == 0;
    }));
    driver->set_connected(false);
}

// The cap's stop restores the tracking the failed landing stop owed: Tracking reads true again, so slews are not
// refused on a mount that tracks. Slewing keeps the landing failure, which is why the axis ran on (#3921).
TEST_CASE("SynScan GOTO landing - the cap after a failed RA landing stop gives Tracking back",
          "[synscan][goto-landing]") {
    LongRaNudge n;
    n.st->fail_t.store(true);
    CHECK(slew_failure(n.clock, *n.driver).find("Landing move stop failed on axis 0") != std::string::npos);
    CHECK_FALSE(n.driver->get_tracking());
    n.st->fail_t.store(false);
    CHECK(alpacacore::test::step_until(n.clock, [&] { return n.st->tracking_mode.load() == 2; },
                                       {.limit = std::chrono::seconds(70)}));
    CHECK(alpacacore::test::step_until(n.clock, [&] { return n.driver->get_tracking(); },
                                       {.limit = std::chrono::seconds(5)}));
    CHECK(slew_failure(n.clock, *n.driver).find("Landing move stop failed on axis 0") != std::string::npos);
    n.driver->set_connected(false);
}

// The same for MoveAxis(0, 0) whose rate command fails: the stop that ends the axis later restores tracking (#3921).
TEST_CASE("SynScan MoveAxis - the stop after a failed MoveAxis(0, 0) gives Tracking back",
          "[synscan][telescope][send-fault]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE_NOTHROW(driver->set_tracking(true));
    REQUIRE_NOTHROW(driver->move_axis(0, 0.5));
    auto& cap_spawn = alpacacore::vendor::synscan::seams_for_testing(*driver).move_axis_cap_spawn;
    SECTION("the cap stops it") {}
    SECTION("the cap cannot start, so its emergency stop does") {
        cap_spawn.set([](std::function<void()>) -> std::thread {
            throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
        });
    }
    std::atomic<int> failures{1};
    SynScanSendFault fault(EHOSTUNREACH, [&](const auto& c) {
        return is_ra_rate(c) && !is_ra_rate_start(c) && failures.fetch_sub(1) > 0;
    });
    fault.arm();
    CHECK_THROWS_AS(driver->move_axis(0, 0.0), alpacacore::AlpacaException);
    REQUIRE(fault.failed() == 1);
    CHECK(alpacacore::test::step_until(clock, [&] { return driver->get_tracking(); },
                                       {.limit = std::chrono::seconds(70)}));
    CHECK(st->tracking_mode.load() == 2);
    cap_spawn.set({});
    driver->set_connected(false);
}

// A landing stop that fails after a newer command took the axes still leaves the axis running: the newer command may
// not stop it either (#3921).
TEST_CASE("SynScan GOTO landing - a failed landing stop is owed after the landing was superseded",
          "[synscan][initiator-supersede][goto-landing][send-fault]") {
    LongDecNudge n;
    SECTION("by a slew whose GOTO is lost") {
        std::atomic<int> failures{3};
        SynScanSendFault fault(EHOSTUNREACH, [&](const std::string& c) {
            return c[0] == 'r' || (is_dec_rate_stop(c) && failures.fetch_sub(1) > 0);
        });
        fault.arm();
        REQUIRE_NOTHROW(n.driver->slew_to_coordinates_async(kTargetRa, kTargetDec));
        CHECK(slew_failure(n.clock, *n.driver).find("SlewToCoordinatesAsync failed") != std::string::npos);
        CHECK(failures.load() <= 0);
        const auto stopped = [&] {
            const auto wire = n.st->wire_log();
            return std::any_of(wire.begin(), wire.end(), is_dec_stop);
        };
        CHECK(alpacacore::test::step_until(n.clock, stopped, {.limit = std::chrono::seconds(70)}));
    }
    SECTION("by an AbortSlew whose stops fail") {
        SynScanSendFault fault(EHOSTUNREACH, [](const std::string& c) { return c[0] == 'M' || is_dec_stop(c); });
        fault.arm();
        CHECK_THROWS_AS(n.driver->abort_slew(), alpacacore::AlpacaException);
        fault.disarm();
        CHECK(capped_dec_stop(n, 0));
    }
    n.driver->set_connected(false);
}

// The same after a newer MoveAxis. The client never sent a MoveAxis on Dec, so the cap that stops the landing move has
// no news for Slewing; the cap of the client's own MoveAxis reports (#3921).
// Falsified by: synscan_telescope_driver.cpp nudge_axis_locked() without its write to cap_explained_move_id_ (Slewing
// raises "MoveAxis on axis 1 ran 60 s").
TEST_CASE("SynScan GOTO landing - a landing move left running by a newer MoveAxis keeps its time limit (#3921)",
          "[synscan][initiator-supersede][goto-landing][send-fault]") {
    LongDecNudge n;
    std::atomic<int> failures{3};
    SynScanSendFault fault(EHOSTUNREACH,
                           [&](const std::string& c) { return is_dec_rate_stop(c) && failures.fetch_sub(1) > 0; });
    fault.arm();
    std::string message;
    const auto raised = [&] {
        return alpacacore::test::error_code_of([&] { (void)n.driver->get_slewing(); }, &message) != 0;
    };
    SECTION("on the other axis") {
        REQUIRE_NOTHROW(n.driver->move_axis(0, 0.1));
        REQUIRE_NOTHROW(n.driver->move_axis(0, 0.0));
        REQUIRE(failures.load() <= 0);
        CHECK(n.driver->get_slewing());  // the Dec axis
        CHECK(capped_dec_stop(n, 0));
        CHECK(n.st->axis_counts_per_s[1].load() == 0.0);
        CHECK(alpacacore::test::step_until(n.clock, [&] { return raised() || !n.driver->get_slewing(); }));
        CHECK_FALSE(raised());
        CAPTURE(message);
        CHECK(message.empty());
    }
    SECTION("on the same axis, which has a limit of its own") {
        REQUIRE_NOTHROW(n.driver->move_axis(1, 0.1));
        REQUIRE(failures.load() == 0);
        CHECK(alpacacore::test::step_until(n.clock, raised, {.limit = std::chrono::seconds(70)}));
        CHECK(message.starts_with("MoveAxis on axis 1 ran 60 s, the longest allowed"));
    }
    n.driver->set_connected(false);
}

// The cap of a landing move cannot start, so the driver stops the axis at once. No initiator lock is held then: a
// MoveAxis that takes the axis during that stop's exchange keeps its flag and its own cap (#3921).
TEST_CASE("SynScan GOTO landing - a MoveAxis during the emergency stop of a landing move keeps its own state",
          "[synscan][goto-landing][send-fault]") {
    LongDecNudge n;
    auto& seams = alpacacore::vendor::synscan::seams_for_testing(*n.driver);
    seams.move_axis_cap_spawn.set([](const std::function<void()>&) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    std::atomic<bool> queued{false};
    std::atomic<int> stops{0};
    std::thread jogger;
    SynScanSendFault fault(EHOSTUNREACH, [&](const auto& c) {
        if (!is_dec_rate_stop(c)) return false;
        const int nth = ++stops;
        if (nth == 4) {  // the emergency stop is on the wire
            seams.move_axis_cap_spawn.set([](std::function<void()> body) { return std::thread(std::move(body)); });
            seams.wire_turn_wait.set([&] { queued = true; });
            jogger = std::thread([&] { CHECK_NOTHROW(n.driver->move_axis(1, 0.1)); });
            (void)alpacacore::test::wait_until([&] { return queued.load(); });
        }
        return nth <= 3;
    });
    fault.arm();
    const auto deadline = Clock::now() + kRealLimit;
    while (!queued.load() && Clock::now() < deadline) step_virtual(n.clock);
    REQUIRE(queued.load());
    jogger.join();
    seams.wire_turn_wait.set({});
    CHECK(n.st->axis_counts_per_s[1].load() != 0.0);
    CHECK(n.driver->get_slewing());
    CHECK(alpacacore::test::step_until(n.clock, [&] { return n.st->axis_counts_per_s[1].load() == 0.0; },
                                       {.limit = std::chrono::seconds(70)}));
    n.driver->set_connected(false);
}

// #3739: the handset goes silent during that move. The stop needs no answer, so it counts as sent, and the slew fails
// at its next read. The axis may still run.
TEST_CASE("SynScan GOTO landing - a landing move that a silent handset did not stop is stopped by the next Connect",
          "[synscan][goto-landing][link-lost][goto-safety][send-fault]") {
    LongDecNudge n;
    // Paused, so that only the slew meets the silence: a fault that the poll latches would end the loop below early.
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*n.driver, true);
    {
        SynScanSendFault silent(EHOSTUNREACH,
                                [](const std::string& command) { return !command.empty() && command[0] != 'P'; });
        silent.arm();
        CHECK_FALSE(slew_failure(n.clock, *n.driver).empty());
        REQUIRE(silent.failed() > 0);
        REQUIRE(n.driver->get_connected());
    }
    n.server->reset_connections();
    alpacacore::vendor::synscan::poll_status_now_for_testing(*n.driver);
    REQUIRE_FALSE(n.driver->get_connected());
    const auto cancels = [&] {
        const auto wire = n.st->wire_log();
        return std::count(wire.begin(), wire.end(), "M");
    };
    const auto before = cancels();
    alpacacore::test::call_stepping(n.clock, [&] { n.driver->set_connected(true); });
    REQUIRE(n.driver->get_connected());
    CHECK(cancels() == before + 1);
    n.driver->set_connected(false);
}

// The same for RA after Tracking=false: the stop is a rate 0 too, with no tracking command after it that the handset
// must answer.
TEST_CASE("SynScan GOTO landing - an RA landing move with Tracking off that a silent handset did not stop is owed",
          "[synscan][goto-landing][link-lost][goto-safety][send-fault]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_counts.store(150);  // 11.6" off: one timed RA move
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE_NOTHROW(driver->set_tracking(true));
    driver->set_guide_rate(alpacacore::GuideRate{2.0 / 3600.0, 2.0 / 3600.0});
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, kTargetDec));
    REQUIRE_NOTHROW(driver->set_tracking(false));  // during the GOTO, before the landing move
    const auto deadline = Clock::now() + kRealLimit;
    while (st->nudge_starts.load() < 1 && Clock::now() < deadline) step_virtual(clock);
    REQUIRE(st->nudge_starts.load() == 1);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    {
        SynScanSendFault silent(EHOSTUNREACH,
                                [](const std::string& command) { return !command.empty() && command[0] != 'P'; });
        silent.arm();
        CHECK_FALSE(slew_failure(clock, *driver).empty());
        REQUIRE(silent.failed() > 0);
        REQUIRE(driver->get_connected());
    }
    server.reset_connections();
    alpacacore::vendor::synscan::poll_status_now_for_testing(*driver);
    REQUIRE_FALSE(driver->get_connected());
    const auto cancels = [&] {
        const auto wire = st->wire_log();
        return std::count(wire.begin(), wire.end(), "M");
    };
    const auto before = cancels();
    alpacacore::test::call_stepping(clock, [&] { driver->set_connected(true); });
    REQUIRE(driver->get_connected());
    CHECK(cancels() == before + 1);
    driver->set_connected(false);
}

// A MoveAxis on Dec takes the landing over, but the RA move whose stop failed runs on: Tracking reads false. A MoveAxis
// on RA has replaced that move and restores the mode itself (#3921).
TEST_CASE("SynScan GOTO landing - Tracking reads false while a newer MoveAxis left an RA landing move running",
          "[synscan][goto-landing][send-fault]") {
    const int axis = GENERATE(0, 1);
    CAPTURE(axis);
    LongRaNudge n;
    std::atomic<int> failures{3};
    SynScanSendFault fault(EHOSTUNREACH, [&](const auto& c) { return c[0] == 'T' && failures.fetch_sub(1) > 0; });
    fault.arm();
    REQUIRE_NOTHROW(n.driver->move_axis(axis, 0.1));
    CHECK(failures.load() == 0);
    CHECK(n.driver->get_tracking() == (axis == 0));
    REQUIRE_NOTHROW(n.driver->move_axis(axis, 0.0));
    CHECK(n.driver->get_tracking() == (axis == 0));
    // The time limit of the RA move ends it and restores tracking.
    CHECK(alpacacore::test::step_until(
        n.clock, [&] { return n.driver->get_tracking() && n.st->ra_motor_speed() == kSiderealArcsecPerSec; },
        {.limit = std::chrono::seconds(70)}));
    n.driver->set_connected(false);
}

// A Disconnect cuts the landing move short, and its interrupt can cost the move its stop: the Disconnect sends it
// before the close, as for a MoveAxis (#3904, #3921). It does not join a blocking slew, so it waits for that move's
// turn.
TEST_CASE("SynScan GOTO landing - a Disconnect during a landing move stops the axis before the close",
          "[synscan][goto-landing][send-fault]") {
    std::thread caller;
    std::atomic<bool> hold{false};
    std::function<void(alpacacore::TelescopeDriver&)> slew = [](auto& d) {
        d.slew_to_coordinates_async(kTargetRa, kTargetDec);
    };
    SECTION("of an async slew") {}
    SECTION("of a blocking slew") {
        hold = true;
        slew = [&](auto& d) {
            caller = std::thread([&d] {
                try {
                    d.slew_to_coordinates(kTargetRa, kTargetDec);
                } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): the Disconnect ends it
                }
            });
        };
    }
    LongDecNudge n(slew);
    std::atomic<bool> queued{false};
    std::atomic<int> failures{3};
    SynScanSendFault fault(EHOSTUNREACH, [&](const std::string& c) {
        if (!is_dec_rate_stop(c)) return false;
        const int left = failures.fetch_sub(1);
        // The last failure of the blocking slew's move waits until the Disconnect is queued behind its turn.
        if (left == 1 && hold.load()) {
            (void)alpacacore::test::wait_until([&] { return queued.load(); }, std::chrono::milliseconds(500));
        }
        return left > 0;
    });
    fault.arm();
    auto& turn_wait = alpacacore::vendor::synscan::seams_for_testing(*n.driver).wire_turn_wait;
    turn_wait.set([&] { queued = true; });
    n.driver->set_connected(false);
    turn_wait.set({});
    if (caller.joinable()) caller.join();
    CHECK(fault.failed() == 3);
    const auto wire = n.st->wire_log();
    CHECK(std::any_of(wire.begin(), wire.end(), is_dec_stop));
}

TEST_CASE("SynScan initiator supersede - AbortSlew during a long landing move waits for its stop only",
          "[synscan][initiator-supersede][goto-landing]") {
    LongDecNudge n;
    // AbortSlew verifies its stop on the task clock (#2412), so it is stepped; it takes the verify's virtual time
    // (well under a second), never the move's remaining seconds.
    const auto t0 = n.clock.now();
    // Stepped only while the abort's own thread waits on the clock (see run_virtual_on_own_thread()).
    REQUIRE_NOTHROW(alpacacore::test::abort_slew_stepping(n.clock, *n.driver));
    CHECK(n.clock.now() - t0 < std::chrono::milliseconds(1500));
    advance_until_abort_verified(n.clock, *n.driver);
    const auto wire = n.st->wire_log();
    std::string order;
    for (const auto& command : wire) order += command.empty() ? '?' : command[0];
    INFO("wire order " << order);
    // The move's stop goes out before AbortSlew's stops (its `M` first).
    const auto stop = std::find_if(wire.begin() + static_cast<std::ptrdiff_t>(n.nudge_start) + 1, wire.end(),
                                   [](const auto& command) { return is_dec_rate_stop(command); });
    const auto abort_m = std::find_if(wire.begin() + static_cast<std::ptrdiff_t>(n.nudge_start) + 1, wire.end(),
                                      [](const auto& command) { return command[0] == 'M'; });
    REQUIRE(stop != wire.end());
    REQUIRE(abort_m != wire.end());
    CHECK(stop < abort_m);
    CHECK(n.st->nudge_count.load() == 1);  // the move was ended once, by its own stop
    // No axis moves: Dec is stopped and RA tracks at the sidereal rate (AbortSlew's tracking restore).
    CHECK(n.st->axis_counts_per_s[1].load() == 0.0);
    CHECK(n.st->ra_motor_speed() == kSiderealArcsecPerSec);
    CHECK_FALSE(n.driver->get_slewing());
    n.driver->set_connected(false);
}

TEST_CASE("SynScan initiator supersede - MoveAxis on the axis of a long landing move waits for its stop only",
          "[synscan][initiator-supersede][goto-landing]") {
    LongDecNudge n;
    const long took = n.time_initiator([&] { n.driver->move_axis(1, 0.1); });
    CHECK(took >= 0);
    CHECK(took < kWaiterBoundMs);
    advance_idle(n.clock, std::chrono::milliseconds(600));
    const auto wire = n.st->wire_log();
    std::string order;
    for (const auto& command : wire) order += command.empty() ? '?' : command[0];
    INFO("wire order " << order);
    // After the move's start: its stop, then MoveAxis's rate, and no stop after that rate.
    const auto first = wire.begin() + static_cast<std::ptrdiff_t>(n.nudge_start) + 1;
    const auto stop = std::find_if(first, wire.end(), [](const auto& command) { return is_dec_rate_stop(command); });
    const auto jog = std::find_if(
        first, wire.end(), [](const auto& command) { return is_dec_rate(command) && !is_dec_rate_stop(command); });
    REQUIRE(stop != wire.end());
    REQUIRE(jog != wire.end());
    CHECK(stop < jog);
    CHECK(std::none_of(jog, wire.end(), [](const auto& command) { return is_dec_rate_stop(command); }));
    // The landing move's stop did not end the jog: Dec runs at the MoveAxis rate (0.1 deg/s, 360"/s), far above the
    // landing move's 2"/s.
    CHECK(n.st->axis_counts_per_s[1].load() > 100.0 * kCountsPerArcsec);
    CHECK(n.driver->get_slewing());
    REQUIRE_NOTHROW(n.driver->move_axis(1, 0.0));
    CHECK(n.st->axis_counts_per_s[1].load() == 0.0);  // no axis is left moving
    n.driver->set_connected(false);
}

namespace {

// A tracking write: `T` and the mode byte (0 is off).
bool is_tracking_write(const std::string& command) { return command.size() >= 2 && command[0] == 'T'; }

}  // namespace

TEST_CASE("SynScan GOTO landing - AbortSlew overtakes the Dec pier read or its queued correction",
          "[synscan][telescope][goto-landing]") {
    const bool during_pier_read = GENERATE(false, true);
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_counts = 0;
    st->dec_offset_script[0] = 150;  // 11.6 arcsec, inside a timed Dec correction's reach
    st->dec_scripted = true;
    alpacacore::test::Latch correction;
    std::atomic<bool> found_pier_read{false};
    std::atomic<bool> queued_correction{false};
    auto reply = responder(st);
    alpacacore::test::FakeMountServer server([&](const std::string& command) {
        // The slew-end measurement reads the pier before the hunt. The nudge reads it again after the
        // precise RA hunt has spent its 1.3 s first-jump budget on this handset without a sawtooth.
        if (command == "p" && st->goto_count.load() && st->position_reads.load() > 12 &&
            !found_pier_read.exchange(true) && during_pier_read) {
            correction.block();
        }
        return reply(command);
    });
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set([&] {
        if (!found_pier_read.load()) return;
        if (!during_pier_read && !queued_correction.exchange(true)) {
            correction.block();
        } else {
            correction.release();  // AbortSlew has taken ownership
        }
    });
    const auto idle = parked_threads(clock);
    driver->slew_to_coordinates_async(kTargetRa, kTargetDec);
    const auto held = [&] { return during_pier_read ? found_pier_read.load() : queued_correction.load(); };
    const auto deadline = Clock::now() + kRealLimit;
    while (!held() && Clock::now() < deadline) {
        if (clock.wait_for_waiter_other_than(idle, std::chrono::milliseconds(10))) {
            clock.advance(kVirtualStep);
            clock.wait_for_woken_settled(std::chrono::milliseconds(100));  // a 10 ms bound outran a loaded host (#3274)
        }
    }
    CAPTURE(during_pier_read, st->position_reads.load(), st->nudge_starts.load());
    REQUIRE(held());
    alpacacore::test::abort_slew_stepping(clock, *driver);
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set({});
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
    CHECK(st->nudge_starts.load() == 0);
    CHECK(st->goto_count.load() == 1);
}

// Tracking is not a motion owner: it claims nothing and the landing goes on, but its `T` waits for the wire turn
// the RA landing move keeps until its stop. On an equatorial mount that stop is the tracking restore `T<mode>`, so a
// write sent during the move would reach the handset first and the restore would turn tracking back on while
// Tracking reads false (decision 0006, "Claim").
TEST_CASE("SynScan initiator supersede - Tracking off during a long RA landing move goes out after its restore",
          "[synscan][initiator-supersede][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_counts.store(150);  // 11.6" off: one timed RA move of several seconds at 2"/s
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_guide_rate(alpacacore::GuideRate{2.0 / 3600.0, 2.0 / 3600.0});
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, kTargetDec));
    const auto deadline = Clock::now() + kRealLimit;
    while (st->nudge_starts.load() < 1 && Clock::now() < deadline) {
        step_virtual(clock);
    }
    REQUIRE(st->nudge_starts.load() == 1);
    const auto started = st->wire_log();
    const auto start = std::find_if(started.begin(), started.end(), is_ra_rate_start);
    REQUIRE(start != started.end());
    const auto move_start = static_cast<std::ptrdiff_t>(start - started.begin());

    std::promise<void> done;
    auto returned = done.get_future();
    std::thread writer([&] {
        try {
            driver->set_tracking(false);
            done.set_value();
        } catch (...) {
            done.set_exception(std::current_exception());
        }
    });
    // Virtual time stands still, so the move does not end and the write waits for its turn.
    CHECK(returned.wait_for(std::chrono::milliseconds(300)) == std::future_status::timeout);
    const auto release_by = Clock::now() + std::chrono::seconds(30);
    while (returned.wait_for(std::chrono::milliseconds(5)) != std::future_status::ready && Clock::now() < release_by) {
        step_virtual(clock);  // the move ends, its restore goes out, then the write
    }
    const bool wrote = returned.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
    if (!wrote) {
        driver->set_connected(false);  // ends the move so the writer can be joined
    }
    writer.join();
    REQUIRE(wrote);
    CHECK_NOTHROW(returned.get());
    // Let the landing finish; it goes on with tracking off.
    const auto settle_by = Clock::now() + kRealLimit;
    while (driver->get_slewing() && Clock::now() < settle_by) {
        step_virtual(clock);
    }
    CHECK_FALSE(driver->get_slewing());

    const auto wire = st->wire_log();
    std::string order;
    for (const auto& command : wire) order += command.empty() ? '?' : command[0];
    INFO("wire order " << order);
    std::vector<int> modes;  // every tracking write after the move's start, in wire order
    for (auto it = wire.begin() + move_start + 1; it != wire.end(); ++it) {
        if (is_tracking_write(*it)) modes.push_back(static_cast<unsigned char>((*it)[1]));
    }
    REQUIRE(modes.size() >= 2);
    CHECK(modes[0] != 0);      // the move's stop: the tracking restore
    CHECK(modes.back() == 0);  // the client's write goes out after it and is the last tracking write
    CHECK(std::count(modes.begin(), modes.end(), 0) == 1);
    CHECK(st->ra_motor_speed() == 0.0);  // the handset is not tracking
    CHECK(st->tracking_mode.load() == 0);
    CHECK_FALSE(driver->get_tracking());
    driver->set_connected(false);
}

// With Tracking off an RA landing move ends with a zero-rate stop, not a tracking write.
TEST_CASE(
    "SynScan GOTO landing - an RA landing move made with Tracking off ends with a rate zero and no tracking write",
    "[synscan][initiator-supersede][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    // A ticket orders writes, but the next position read can precede T0. Keep the RA error outside tolerance
    // so the second move is necessary even when the handset has had no time to drift (#3585).
    st->ignore_nudges.store(true);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, kTargetDec));
    const auto deadline = Clock::now() + kRealLimit;
    while (st->nudge_starts.load() < 1 && Clock::now() < deadline) {
        step_virtual(clock);
    }
    REQUIRE(st->nudge_starts.load() == 1);
    // Step virtual time only once the write holds its ticket: until then the move can end and the landing finish
    // first, and the write would not be queued behind it.
    std::atomic<std::thread::id> writer_id{};
    std::atomic<bool> ticketed{false};
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set([&] {
        if (std::this_thread::get_id() == writer_id.load()) ticketed.store(true);
    });
    std::thread writer([&] {
        writer_id.store(std::this_thread::get_id());
        driver->set_tracking(false);  // queued behind the move: goes out after its stop
    });
    while (!ticketed.load() && Clock::now() < deadline) {
        std::this_thread::yield();
    }
    while (driver->get_slewing() && Clock::now() < deadline) {
        step_virtual(clock);
    }
    writer.join();
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set({});
    REQUIRE(ticketed.load());  // else the write was never queued behind the move
    CHECK_FALSE(driver->get_slewing());
    const auto wire = st->wire_log();
    std::string order;
    for (const auto& command : wire) order += command.empty() ? '?' : command[0];
    INFO("wire order " << order);
    const auto off =
        std::find_if(wire.begin(), wire.end(), [](const auto& c) { return is_tracking_write(c) && c[1] == 0; });
    REQUIRE(off != wire.end());
    const auto second_move = std::find_if(off, wire.end(), is_ra_rate_start);
    REQUIRE(second_move != wire.end());
    REQUIRE(second_move + 1 != wire.end());
    const auto& stop = *(second_move + 1);
    REQUIRE(is_ra_rate(stop));
    CHECK(stop[4] == 0);
    CHECK(stop[5] == 0);
    CHECK(std::none_of(off + 1, wire.end(), is_tracking_write));
    driver->set_connected(false);
}

namespace {

// A Tracking write queued behind the RA landing move, then `initiator` (AbortSlew, or MoveAxis(0, 0)) behind it: the
// write's `T0` goes out first, so the initiator's tracking restore must use the mode at its own turn (off), not the
// one cached when it was called.
void check_initiator_behind_queued_tracking_write(
    const std::function<void(alpacacore::TelescopeDriver&, alpacacore::test::FakeTaskClock&)>& initiator) {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_counts.store(150);  // 11.6" off: one timed RA move of several seconds at 2"/s
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_guide_rate(alpacacore::GuideRate{2.0 / 3600.0, 2.0 / 3600.0});
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, kTargetDec));
    const auto deadline = Clock::now() + kRealLimit;
    while (st->nudge_starts.load() < 1 && Clock::now() < deadline) {
        step_virtual(clock);
    }
    REQUIRE(st->nudge_starts.load() == 1);
    const auto started = st->wire_log();
    const auto start = std::find_if(started.begin(), started.end(), is_ra_rate_start);
    REQUIRE(start != started.end());
    const auto move_start = static_cast<std::ptrdiff_t>(start - started.begin());

    std::promise<void> written;
    auto write_done = written.get_future();
    std::thread writer([&] {
        try {
            driver->set_tracking(false);
            written.set_value();
        } catch (...) {
            written.set_exception(std::current_exception());
        }
    });
    // Virtual time stands still: the write has its ticket and waits for the move's turn.
    CHECK(write_done.wait_for(std::chrono::milliseconds(300)) == std::future_status::timeout);
    // The initiator claims, which ends the move at once; it then waits for the write's turn.
    std::exception_ptr initiator_error;
    try {
        initiator(*driver, clock);
    } catch (...) {
        initiator_error = std::current_exception();
    }
    const bool wrote = write_done.wait_for(std::chrono::seconds(3)) == std::future_status::ready;
    if (!wrote) {
        driver->set_connected(false);  // ends the move so the writer can be joined
    }
    writer.join();
    REQUIRE(wrote);
    CHECK_NOTHROW(write_done.get());
    CHECK_FALSE(initiator_error);
    advance_until_abort_verified(clock, *driver);

    const auto wire = st->wire_log();
    std::string order;
    for (const auto& command : wire) order += command.empty() ? '?' : command[0];
    INFO("wire order " << order);
    std::vector<int> modes;  // every tracking write after the move's start, in wire order
    for (auto it = wire.begin() + move_start + 1; it != wire.end(); ++it) {
        if (is_tracking_write(*it)) modes.push_back(static_cast<unsigned char>((*it)[1]));
    }
    REQUIRE_FALSE(modes.empty());
    CHECK(modes.back() == 0);  // nothing turned tracking back on after the client's write
    CHECK(st->ra_motor_speed() == 0.0);
    CHECK(st->tracking_mode.load() == 0);
    CHECK_FALSE(driver->get_tracking());
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

}  // namespace

TEST_CASE("SynScan initiator supersede - AbortSlew queued behind a Tracking write keeps tracking off",
          "[synscan][initiator-supersede][goto-landing]") {
    // AbortSlew verifies its stop on the task clock (#2412).
    check_initiator_behind_queued_tracking_write(
        [](auto& driver, auto& clock) { alpacacore::test::abort_slew_stepping(clock, driver); });
}

TEST_CASE("SynScan initiator supersede - an RA MoveAxis stop queued behind a Tracking write keeps tracking off",
          "[synscan][initiator-supersede][goto-landing]") {
    check_initiator_behind_queued_tracking_write([](auto& driver, auto&) { driver.move_axis(0, 0.0); });
}

// With no motion in flight the turn is free: the write goes out at once and is the same `T` as before.
TEST_CASE("SynScan initiator supersede - a Tracking write while idle sends its T at once",
          "[synscan][initiator-supersede][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    for (const bool on : {false, true}) {
        INFO("Tracking " << on);
        const auto before = st->wire_log().size();
        const auto t0 = Clock::now();
        REQUIRE_NOTHROW(driver->set_tracking(on));
        CHECK(std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t0).count() < 500);
        const auto wire = st->wire_log();
        REQUIRE(wire.size() == before + 1);
        // 2: equatorial tracking (model 50 is an EQ mount), in either hemisphere.
        CHECK(wire.back() == (on ? std::string("T\x02", 2) : std::string("T\x00", 2)));
        CHECK(st->tracking_mode.load() == (on ? 2 : 0));
        CHECK(driver->get_tracking() == on);
    }
    driver->set_connected(false);
}

TEST_CASE(
    "SynScan GOTO landing - a read on either side of a slightly misplaced tick is resolved by the last known RA "
    "(#1030)",
    "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_counts.store(165);
    st->sawtooth_epoch.store(st->now().time_since_epoch().count());
    st->sawtooth.store(true);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }));
    const auto epoch = st->sawtooth_epoch.load();

    // The handset's tick 150 ms later than the driver's anchor: a read 40 ms before the tick is at the bottom of
    // the ramp while the anchor says the second just began (12.8" low uncorrected). Then 150 ms earlier: a read
    // 40 ms after the tick is at the top while the anchor says the second is nearly over (12.8" high). Each is a
    // whole second off without the other side; the shift is well outside the anchor's own 25 ms uncertainty.
    // Once the side is right the residual is the shift itself (150 ms = 2.25") plus the anchor's and the phase
    // wait's own margins; the wrong side is 12-14" off.
    for (const auto& [shift_ms, phase] : {std::pair{150, 0.96}, std::pair{-150, 0.04}}) {
        st->sawtooth_epoch.store(epoch + Clock::duration(std::chrono::milliseconds(shift_ms)).count());
        advance_idle(clock, std::chrono::milliseconds(2100));
        advance_to_sawtooth_phase(clock, *st, phase);
        INFO("tick shifted " << shift_ms << " ms, read at phase " << phase);
        CHECK(ra_error_arcsec(*driver, kTargetRa) < 5.0);
    }
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO landing - a landing the handset re-rolls by one second of RA still converges (#1030)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_counts.store(165);
    st->reroll.store(true);
    st->sawtooth_epoch.store(st->now().time_since_epoch().count());
    st->sawtooth.store(true);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);

    for (int slew = 0; slew < 2; ++slew) {  // the second GOTO is the re-rolled one
        REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }));
        CHECK(ra_error_arcsec(*driver, kTargetRa) < 3.0);
        CHECK(dec_error_arcsec(*driver, kTargetDec) < 3.0);
    }
    CHECK(st->goto_count.load() == 2);  // one per slew
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO landing - a residual beyond a timed move's reach gets one re-GOTO first (#1030)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_counts.store(1300);  // 100": beyond 8 s at the default 7.5"/s guide rate
    st->reroll.store(true);            // the re-GOTO lands a second east, so a move still finishes it
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }));

    CHECK(st->goto_count.load() == 2);  // the GOTO and one re-GOTO, then timed moves
    CHECK(st->nudge_count.load() >= 1);
    CHECK(ra_error_arcsec(*driver, kTargetRa) < 3.0);
    driver->set_connected(false);
}

// Cancel at the first wire turn after the initial GOTO. The claim is gone and the handset says idle, so only
// the start hold can keep a pulse out and prevent the RA stop from sampling tracking during the transition.
TEST_CASE("SynScan hold window - a cancelled refinement still guards the axes until the stop",
          "[synscan][telescope][goto-landing][hold-window]") {
    namespace sc = alpacacore::vendor::synscan;
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_counts.store(1300);  // outside the timed move's reach
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    sc::set_status_poll_paused_for_testing(*driver, true);
    sc::seams_for_testing(*driver).wire_turn_wait.set([&] {
        if (st->goto_count.load() == 1) sc::cancel_motion_for_testing(*driver);
    });
    alpacacore::test::require_alpaca_error(
        [&] { run_virtual_on_own_thread(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }); },
        alpacacore::AlpacaError::InvalidOperation);
    sc::seams_for_testing(*driver).wire_turn_wait.set({});
    REQUIRE(st->goto_count.load() == 1);
    sc::poll_status_now_for_testing(*driver);
    CHECK(driver->get_slewing());
    const int reads = st->status_reads.load();
    alpacacore::test::require_alpaca_error([&] { driver->pulse_guide(0, 100); },
                                           alpacacore::AlpacaError::InvalidOperation);
    driver->move_axis(0, 0.0);
    CHECK(st->status_reads.load() == reads);
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// Decision 0022 rule 3 (#3330): the first GOTO lands on the handset's stopped status, about 0.3 s in, and the
// refinement still runs: its re-GOTO goes out before the 8 s Slewing hold of the first GOTO would have ended.
TEST_CASE("SynScan GOTO landing - an early landing still sends its refinement re-GOTO before the 8 s hold ends",
          "[synscan][telescope][goto-landing][hold-window]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_counts.store(1300);  // 100": beyond a timed move's reach, so the refinement sends a re-GOTO
    st->reroll.store(true);            // the re-GOTO lands a second east, so a move still finishes it
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    // As in the settle case: the paused poll's own wait must not count as the slew being parked.
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(10)));
    const std::size_t parked = clock.waiter_count();

    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }, parked + 1));

    REQUIRE(st->goto_count.load() == 2);  // the GOTO and the refinement's re-GOTO
    const auto first = Clock::time_point(Clock::duration(st->first_goto_at.load()));
    const auto second = Clock::time_point(Clock::duration(st->second_goto_at.load()));
    CHECK(second - first < std::chrono::seconds(8));
    driver->set_connected(false);
}

namespace {

// 38,100 counts (2,941"): the RA miss of the handset's first GOTO in the #1105 TRACE.
constexpr uint32_t kFarMissCounts = 38100;

// Waits for an async slew to end. Returns the DriverException message if a Slewing read throws, else "".
// `idle` is parked_threads() read before the slew started (step_virtual()).
std::string wait_async_slew(alpacacore::test::FakeTaskClock& clock, alpacacore::TelescopeDriver& driver,
                            const std::set<std::thread::id>& idle) {
    const auto deadline = Clock::now() + kRealLimit;
    try {
        while (driver.get_slewing() && Clock::now() < deadline) {
            step_virtual(clock, 1, idle);
        }
    } catch (const alpacacore::AlpacaException& e) {
        CHECK(e.error_code() == alpacacore::AlpacaError::DriverException);
        return e.what();
    }
    return "";
}

}  // namespace

TEST_CASE("SynScan GOTO landing - a GOTO the handset ends 49 arcmin off is repeated once to the same target (#1105)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_script[0].store(kFarMissCounts);
    st->ra_scripted.store(true);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);

    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }));

    CHECK(st->goto_count.load() == 2);
    // The repeat aims at the target itself: one aimed by the 49' residual would land 49' west.
    CHECK(st->commanded_ra[1].load() == st->commanded_ra[0].load());
    CHECK(ra_error_arcsec(*driver, kTargetRa) < 3.0);
    CHECK(dec_error_arcsec(*driver, kTargetDec) < 3.0);
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO landing - an acknowledged repeat that never starts gets its own start grace",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_scripted = true;
    st->ra_offset_script[0] = kFarMissCounts;
    alpacacore::test::FakeMountServer server([&, reply = responder(st)](const std::string& command) {
        const bool repeat = command.starts_with('r') && st->goto_count.load() == 1;
        if (repeat) st->refuse_goto = true;
        auto answer = reply(command);
        if (repeat) {
            st->goto_status_unread = 0;
            st->goto_ms = 0;
            clock.advance(std::chrono::seconds(2));  // the retry's forced-Slewing window expires during its ACK
        }
        return answer;
    });
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    const auto idle = parked_threads(clock);
    driver->slew_to_coordinates_async(kTargetRa, kTargetDec);
    const auto failure = wait_async_slew(clock, *driver, idle);
    CHECK(failure.find("the mount never started moving") != std::string::npos);
    CHECK(st->goto_count.load() == 2);
    CHECK(st->goto_stopped.load());
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO landing - AbortSlew before or after a repeat dispatch prevents another GOTO",
          "[synscan][telescope][goto-landing]") {
    const bool far_miss = GENERATE(false, true);
    const bool before_dispatch = GENERATE(false, true);
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_scripted = true;
    st->ra_offset_script[0] = far_miss ? kFarMissCounts : 2400;  // 185 arcsec exceeds the timed nudge's reach
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    alpacacore::test::Latch dispatch;
    std::atomic<bool> first_repeat{false};
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set([&] {
        if (st->goto_count.load() == 0) return;
        if (!first_repeat.exchange(true)) {
            st->goto_ms = 100000;  // once sent, the repeat stays in progress until AbortSlew
            if (before_dispatch) dispatch.block();
        } else {
            dispatch.release();  // AbortSlew has claimed the mount and taken its ticket
        }
    });
    const auto idle = parked_threads(clock);
    driver->slew_to_coordinates_async(kTargetRa, kTargetDec);
    const auto deadline = Clock::now() + kRealLimit;
    const auto ready = [&] { return before_dispatch ? first_repeat.load() : st->goto_count.load() == 2; };
    while (!ready() && Clock::now() < deadline) {
        // The wire-turn latch holds the woken worker, so this does not wait for it to park again. It does wait
        // (bounded) for the woken threads to settle: steps that outrun the body pile up virtual time with the poll
        // paused, and on a loaded host aged the frame past the 30 s loss bound before AbortSlew (#3274).
        if (clock.wait_for_waiter_other_than(idle, std::chrono::milliseconds(10))) {
            clock.advance(kVirtualStep);
            clock.wait_for_woken_settled(std::chrono::milliseconds(100));
        }
    }
    REQUIRE(ready());
    alpacacore::test::abort_slew_stepping(clock, *driver);
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set({});
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);  // join the older landing before inspecting its final commands
    CHECK(st->goto_count.load() == (before_dispatch ? 1 : 2));
    CHECK(st->nudge_starts.load() == 0);
}

TEST_CASE("SynScan GOTO landing - a GOTO that misses by 49 arcmin twice fails the slew (#1105)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_script[0].store(kFarMissCounts);
    st->ra_offset_script[1].store(kFarMissCounts);
    st->ra_scripted.store(true);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);

    bool threw = false;
    try {
        run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); });
    } catch (const alpacacore::AlpacaException& e) {
        threw = true;
        CHECK(e.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(e.what()).find("arcsec") != std::string::npos);
    }
    CHECK(threw);
    CHECK(st->goto_count.load() == 2);  // one repeat, never a third GOTO
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// Decision 0022 rule 2 (#1836): the landing re-GOTO of a SlewToCoordinates arms the kRefineStartForce window before it
// is sent; a send that throws clears it, so Slewing reads false as soon as the call has failed. The first GOTO lands
// 49' off and the handset never answers the repeat, so its send times out. The status poll is paused and run_virtual
// waits for both the poll's own wait and the caller's (min_waiters 2), so no virtual time passes during that timeout.
TEST_CASE("SynScan hold window - a landing re-GOTO whose send fails leaves Slewing false",
          "[synscan][telescope][goto-landing][hold-window]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_script[0].store(kFarMissCounts);
    st->ra_scripted.store(true);
    std::atomic<int> repeats_refused{0};
    alpacacore::test::FakeMountServer server(
        [&repeats_refused, st, inner = responder(st)](const std::string& chunk) -> std::string {
            if (!chunk.empty() && chunk[0] == 'r' && st->goto_count.load() >= 1) {
                repeats_refused.fetch_add(1);
                return "";  // no reply: the repeat's send times out
            }
            return inner(chunk);
        });
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, 300);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    REQUIRE_THROWS(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }, 2));
    REQUIRE(st->goto_count.load() == 1);
    REQUIRE(repeats_refused.load() == 1);
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

// #3371: a landing re-GOTO whose send fails after a blocking slew took over leaves that slew's Slewing alone.
// Falsified by: synscan_telescope_driver.cpp send_goto_in_turn_locked() with `if (true)` for `if (owns())`, (Slewing
// reads false while the newer GOTO goes out).
TEST_CASE("SynScan hold window - a landing re-GOTO whose send fails after a newer slew took over keeps Slewing true",
          "[synscan][telescope][goto-landing][hold-window]") {
    namespace sc = alpacacore::vendor::synscan;
    using SynScanSendFault = alpacacore::test::SendFaultGuard<sc::SynScanProtocolWrapper>;
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_script[0].store(kFarMissCounts);
    st->ra_scripted.store(true);
    alpacacore::test::Latch newer_goto;
    alpacacore::test::FakeMountServer server([&, inner = responder(st)](const std::string& chunk) -> std::string {
        if (!chunk.empty() && chunk[0] == 'r' && st->goto_count.load() == 1) newer_goto.block();
        return inner(chunk);
    });
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    const alpacacore::test::ReleaseLatchOnExit release{newer_goto};
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    sc::set_status_poll_paused_for_testing(*driver, true);

    std::atomic<bool> repeat_reached{false};
    std::atomic<bool> queued{false};
    std::atomic<bool> took_over{false};
    std::atomic<bool> newer_done{false};
    std::thread newer;
    SynScanSendFault fault(EHOSTUNREACH, [&](const std::string& command) {
        if (command.empty() || command[0] != 'r' || st->goto_count.load() != 1 || repeat_reached) return false;
        // On the older body's thread, inside the send of its repeat: the blocking slew arms its window and queues.
        sc::seams_for_testing(*driver).wire_turn_wait.set([&] { queued = true; });
        repeat_reached = true;
        newer = std::thread([&] {
            static_cast<void>(
                alpacacore::test::worker_code_of([&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }));
            newer_done = true;
        });
        took_over = alpacacore::test::wait_until([&] { return queued.load(); }, std::chrono::seconds(5));
        return true;
    });
    fault.arm();
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, kTargetDec));
    static_cast<void>(alpacacore::test::step_until(clock, [&] { return repeat_reached.load(); },
                                                   {.step = std::chrono::milliseconds(50)}));
    const bool sent = repeat_reached && newer_goto.wait_entered();  // after the older send failed
    const bool slewing = sent && driver->get_slewing();
    newer_goto.release();
    if (repeat_reached) {
        CHECK(alpacacore::test::wait_for_caller(clock, newer.get_id(), [&] { return newer_done.load(); }));
        clock.drain_until([&] { return newer_done.load(); }, std::chrono::milliseconds(50), std::chrono::seconds(120));
        newer.join();
    }
    sc::seams_for_testing(*driver).wire_turn_wait.set({});
    REQUIRE(sent);
    CHECK(took_over);
    CHECK(fault.failed() == 1);
    CHECK(slewing);
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO landing - an async GOTO ending 49 arcmin off is repeated while Slewing stays true (#1105)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_script[0].store(kFarMissCounts);
    st->ra_scripted.store(true);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);

    const auto idle = parked_threads(clock);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, kTargetDec));
    CHECK(wait_async_slew(clock, *driver, idle).empty());

    // Slewing fell only after the repeat GOTO and its landing moves.
    CHECK_FALSE(driver->get_slewing());
    CHECK(st->goto_count.load() == 2);
    CHECK(st->commanded_ra[1].load() == st->commanded_ra[0].load());
    CHECK(ra_error_arcsec(*driver, kTargetRa) < 3.0);
    driver->set_connected(false);
}

// The status poll is paused, as when its ticks wait behind a landing and are dropped: the frame then holds the position
// the driver read at the end of the first GOTO, with the age of the last poll. That read is the second GOTO's start.
TEST_CASE("SynScan GOTO landing - a GOTO sent right after a landing is repeated on a far miss",
          "[synscan][telescope][goto-landing]") {
    const bool start_is_fresh = GENERATE(true, false);
    CAPTURE(start_is_fresh);
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_counts.store(0);
    st->ra_offset_script[1].store(kFarMissCounts);
    st->ra_scripted.store(true);
    st->goto_ms.store(4000);  // the first GOTO alone outlasts the 3 s a polled frame stays fresh
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    const auto idle = parked_threads(clock);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, kTargetDec));
    REQUIRE(wait_async_slew(clock, *driver, idle).empty());
    REQUIRE(st->goto_count.load() == 1);

    if (!start_is_fresh) {
        clock.advance(std::chrono::seconds(4));  // no poll and no landing within 3 s: the start is not known (#2763)
    }
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, kTargetDec - 20.0));
    const std::string error = wait_async_slew(clock, *driver, idle);
    if (start_is_fresh) {
        CHECK(error.empty());
        CHECK(st->goto_count.load() == 3);
        CHECK(st->commanded_ra[2].load() == st->commanded_ra[1].load());
    } else {
        CHECK(error.find("the GOTO was not repeated") != std::string::npos);
        CHECK(st->goto_count.load() == 2);
    }
    driver->set_connected(false);
}

// The position read at the last landing is no start once the mount was moved off it with no poll since: a jog, a guide
// pulse or a GOTO that was aborted.
TEST_CASE("SynScan GOTO landing - a motion after a landing leaves the start of the next GOTO unknown (#4192)",
          "[synscan][telescope][goto-landing]") {
    const std::string between = GENERATE(std::string("jog"), std::string("pulse"), std::string("aborted GOTO"));
    CAPTURE(between);
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    const int missed = between == "aborted GOTO" ? 2 : 1;
    st->ra_offset_counts.store(0);
    st->ra_offset_script[missed].store(kFarMissCounts);
    st->ra_scripted.store(true);
    st->goto_ms.store(4000);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    const auto idle = parked_threads(clock);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, kTargetDec));
    REQUIRE(wait_async_slew(clock, *driver, idle).empty());

    if (between == "jog") {
        driver->move_axis(1, 0.1);
        driver->move_axis(1, 0.0);
    } else if (between == "pulse") {
        driver->pulse_guide(0, 100);
        for (int i = 0; i < 30 && driver->get_is_pulse_guiding(); ++i) {
            clock.advance(std::chrono::milliseconds(50));
            clock.wait_for_woken_settled(std::chrono::seconds(5));
        }
        REQUIRE_FALSE(driver->get_is_pulse_guiding());
    } else {
        driver->slew_to_coordinates_async(kTargetRa, kTargetDec - 10.0);
        REQUIRE(alpacacore::test::wait_until([&] { return st->goto_count.load() == 2; }, std::chrono::seconds(5)));
        driver->abort_slew();
    }
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, kTargetDec - 20.0));
    const std::string error = wait_async_slew(clock, *driver, idle);
    CHECK(error.find("the GOTO was not repeated") != std::string::npos);
    CHECK(st->goto_count.load() == missed + 1);
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO landing - an async GOTO that misses by 49 arcmin twice is reported through Slewing (#1105)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_script[0].store(kFarMissCounts);
    st->ra_offset_script[1].store(kFarMissCounts);
    st->ra_scripted.store(true);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);

    const auto idle = parked_threads(clock);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, kTargetDec));
    const std::string error = wait_async_slew(clock, *driver, idle);

    CHECK(error.find("arcsec") != std::string::npos);
    CHECK(st->goto_count.load() == 2);
    driver->set_connected(false);
}

// #2763: a GOTO the handset refused (acknowledged, never moved) or that a limit stopped part-way is never repeated:
// the one repeat of #1105 is for a mount that moved most of the way and ended far off the aim.
TEST_CASE("SynScan GOTO safety - a GOTO the mount never moves for is not repeated and Slewing raises (#2763)",
          "[synscan][telescope][goto-landing][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->refuse_goto.store(true);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    const uint32_t start_ra = st->ra_now();
    const uint32_t start_dec = st->dec_raw.load();

    const auto idle = parked_threads(clock);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, kTargetDec));
    const std::string error = wait_async_slew(clock, *driver, idle);

    CHECK(error.find("not repeated") != std::string::npos);
    CHECK(st->goto_count.load() == 1);  // the ledger: one GOTO, no repeat
    CHECK(st->commanded_ra[1].load() == 0);
    CHECK(st->ra_now() == start_ra);  // the position: the mount never moved
    CHECK(st->dec_raw.load() == start_dec);
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO safety - a blocking GOTO the mount never moves for throws without a repeat (#2763)",
          "[synscan][telescope][goto-landing][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->refuse_goto.store(true);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    const uint32_t start_ra = st->ra_now();

    bool threw = false;
    try {
        run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); });
    } catch (const alpacacore::AlpacaException& e) {
        threw = true;
        CHECK(e.error_code() == alpacacore::AlpacaError::DriverException);
        CHECK(std::string(e.what()).find("not repeated") != std::string::npos);
    }
    CHECK(threw);
    CHECK(st->goto_count.load() == 1);
    CHECK(st->ra_now() == start_ra);
    CHECK_FALSE(driver->get_slewing());
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO safety - a GOTO a limit stops half way is not repeated and Slewing raises (#2763)",
          "[synscan][telescope][goto-landing][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->goto_fraction.store(0.5);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    const uint32_t start_ra = st->ra_now();

    const auto idle = parked_threads(clock);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, kTargetDec));
    const std::string error = wait_async_slew(clock, *driver, idle);

    CHECK(error.find("not repeated") != std::string::npos);
    CHECK(st->goto_count.load() == 1);
    CHECK(st->commanded_ra[1].load() == 0);
    // The position: it moved about half of the 0.5 h to the target and stopped there.
    const uint32_t aim = st->commanded_ra[0].load();
    const int32_t travelled = static_cast<int32_t>(st->ra_now()) - static_cast<int32_t>(start_ra);
    const int32_t planned = static_cast<int32_t>(aim) - static_cast<int32_t>(start_ra);
    CHECK(std::abs(travelled - planned / 2) < 400);
    driver->set_connected(false);
}

// #2763: the fraction rule alone repeats a limit stop in the last quarter; the repeat also needs the #1105 shape
// (Dec within 600", RA within 1 degree of the target).
TEST_CASE("SynScan GOTO safety - a GOTO a limit stops in the last quarter is not repeated and Slewing raises (#2763)",
          "[synscan][telescope][goto-landing][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->goto_fraction.store(0.85);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    const uint32_t start_ra = st->ra_now();

    const auto idle = parked_threads(clock);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, kTargetDec));
    const std::string error = wait_async_slew(clock, *driver, idle);

    CHECK(error.find("not repeated") != std::string::npos);
    CHECK(st->goto_count.load() == 1);
    CHECK(st->commanded_ra[1].load() == 0);
    // The position: it moved about 85% of the way to the aim and stopped there.
    const uint32_t aim = st->commanded_ra[0].load();
    const int32_t travelled = static_cast<int32_t>(st->ra_now()) - static_cast<int32_t>(start_ra);
    const int32_t planned = static_cast<int32_t>(aim) - static_cast<int32_t>(start_ra);
    CHECK(std::abs(travelled - static_cast<int32_t>(planned * 0.85)) < 400);
    driver->set_connected(false);
}

// Each half of the #1105 shape on its own: a single-axis slew a limit stops at 85% misses on that axis only, inside
// the fraction rule, so only that axis's bound refuses the repeat.
TEST_CASE("SynScan GOTO safety - a Dec-only GOTO a limit stops in the last quarter is not repeated (#2763)",
          "[synscan][telescope][goto-landing][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->goto_fraction.store(0.85);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    const uint32_t start_dec = st->dec_raw.load();

    // 10 degrees south from Dec 22.5: the landing misses by 1.5 degrees in Dec and nothing in RA.
    const auto idle = parked_threads(clock);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(driver->get_right_ascension(), 12.5));
    const std::string error = wait_async_slew(clock, *driver, idle);

    CHECK(error.find("not repeated") != std::string::npos);
    CHECK(st->goto_count.load() == 1);
    CHECK(st->commanded_dec[1].load() == 0);
    const int32_t travelled = static_cast<int32_t>(st->dec_raw.load()) - static_cast<int32_t>(start_dec);
    const int32_t planned = static_cast<int32_t>(st->commanded_dec[0].load()) - static_cast<int32_t>(start_dec);
    CHECK(std::abs(travelled - static_cast<int32_t>(planned * 0.85)) < 400);
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO safety - an RA-only GOTO a limit stops in the last quarter is not repeated (#2763)",
          "[synscan][telescope][goto-landing][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->goto_fraction.store(0.85);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    const uint32_t start_ra = st->ra_now();
    const uint32_t start_dec = st->dec_raw.load();

    // The landing misses by about 4,000" in RA and nothing in Dec.
    const auto idle = parked_threads(clock);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, driver->get_declination()));
    const std::string error = wait_async_slew(clock, *driver, idle);

    CHECK(error.find("not repeated") != std::string::npos);
    CHECK(st->goto_count.load() == 1);
    CHECK(st->commanded_ra[1].load() == 0);
    const int32_t travelled = static_cast<int32_t>(st->ra_now()) - static_cast<int32_t>(start_ra);
    const int32_t planned = static_cast<int32_t>(st->commanded_ra[0].load()) - static_cast<int32_t>(start_ra);
    CHECK(std::abs(travelled - static_cast<int32_t>(planned * 0.85)) < 400);
    CHECK(std::abs(static_cast<int32_t>(st->dec_raw.load()) - static_cast<int32_t>(start_dec)) < 400);
    driver->set_connected(false);
}

// The cap's other side: a stop at 95% of the way lands Dec within 600" and RA within 1 degree, the #1105 shape, so
// it gets the one repeat.
TEST_CASE("SynScan GOTO safety - a GOTO ending 95 percent of the way with a small miss is repeated once (#2763)",
          "[synscan][telescope][goto-landing][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->goto_fraction.store(0.95);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);

    const auto idle = parked_threads(clock);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, kTargetDec));
    wait_async_slew(clock, *driver, idle);

    CHECK(st->goto_count.load() >= 2);
    CHECK(st->commanded_ra[1].load() == st->commanded_ra[0].load());
    driver->set_connected(false);
}

// The repeat's bounds are inclusive. Each case below lands the first GOTO exactly on one bound (the other terms of the
// #1105 shape well inside theirs), the repeat lands on the target, and the slew must succeed with two GOTOs.
// 1/6 and 1/15 are chosen so that the arcsec products of the driver's arithmetic come out as exactly 600.0 and 3600.0.
TEST_CASE("SynScan GOTO safety - a far miss ending exactly 600 arcsec off in Dec is repeated once (#2763)",
          "[synscan][telescope][goto-landing][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    constexpr double kDec = 1.0 / 6.0;
    // The first GOTO lands Dec at raw 0, so its Dec miss is kDec * 3600 = 600.0; RA misses by about 2,970".
    st->ra_scripted.store(true);
    st->ra_offset_script[0].store(kFarMissCounts);
    st->dec_scripted.store(true);
    st->dec_offset_script[0].store(-static_cast<int32_t>(std::lround(kDec / 360.0 * 16777216.0)));
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);

    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kDec); }));

    CHECK(st->goto_count.load() == 2);
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO safety - a far miss ending exactly 3600 arcsec off in RA is repeated once (#2763)",
          "[synscan][telescope][goto-landing][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    constexpr double kRa = 1.0 / 15.0;
    constexpr uint32_t kAimCounts = 46603;  // kRa hours as 24-bit counts
    // The first GOTO lands RA at raw 0, so its RA miss is kRa * 15 * 3600 = 3600.0; Dec lands on the aim.
    st->ra_offset_counts.store(0);
    st->ra_scripted.store(true);
    st->ra_offset_script[0].store((kCountsMask + 1 - kAimCounts) & kCountsMask);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);

    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kRa, kTargetDec); }));

    CHECK(st->goto_count.load() == 2);
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO safety - a far miss of exactly a quarter of the starting miss is repeated once (#2763)",
          "[synscan][telescope][goto-landing][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    // The mount starts 80,000 counts (6,180") west of the aim, and the first GOTO lands 20,000 counts (1,545") east of
    // it: exactly 1/4 of the starting miss, in counts that make every product of the driver exact. Dec is on the aim.
    constexpr uint32_t kAimRaCounts = 0x400000;  // 6 h
    st->set_ra(kAimRaCounts + 80000);
    st->ra_offset_counts.store(0);
    st->ra_scripted.store(true);
    st->ra_offset_script[0].store(20000);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);

    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(6.0, 22.5); }));

    CHECK(st->goto_count.load() == 2);
    driver->set_connected(false);
}

// The landing limits are inclusive in the driver's arithmetic, at exactly kLandingToleranceArcsec (3"), a timed move's
// reach (8 s at the guide rate: 120" at 15"/s) and kLandingFarMissArcsec (600"). Each case below lands the first GOTO
// at raw 0 on one axis, so the driver reads that axis as exactly 0.0, and aims at the double whose miss from 0.0 the
// driver computes as exactly the limit (found by the search below, with the driver's own expressions).
namespace {

// The 24-bit counts the driver sends for an aim (encode_angle(): round(degrees / 360 * 2^24)).
uint32_t counts_of_hours(double hours) {
    return static_cast<uint32_t>(std::lround(hours / 24.0 * 16777216.0)) & kCountsMask;
}
int32_t counts_of_degrees(double degrees) { return static_cast<int32_t>(std::lround(degrees / 360.0 * 16777216.0)); }

// The first double outward from `estimate` for which `miss` gives exactly `limit`.
template <typename Miss>
double exactly_at(double estimate, double limit, Miss&& miss) {
    double up = estimate;
    double down = estimate;
    for (int i = 0; i < 100000; ++i) {
        if (miss(up) == limit) return up;
        if (miss(down) == limit) return down;
        up = std::nextafter(up, 1e9);
        down = std::nextafter(down, -1e9);
    }
    FAIL("no aim gives a miss of exactly " << limit);
    return estimate;
}

// The RA aim (hours) whose miss on the sky from an RA read of 0.0 at the target `dec` is exactly `limit` arcsec:
// refine_goto_landing_rounds_locked()'s ra_error_arcsec times cos(dec).
double ra_aim_missing_by(double limit, double dec) {
    const auto sky = [dec](double ra) {
        const double ra_error_arcsec = std::abs(alpacacore::util::shortest_ra_delta_hours(ra, 0.0)) * 15.0 * 3600.0;
        return ra_error_arcsec * std::cos(dec * std::numbers::pi / 180.0);
    };
    return exactly_at(limit / 54000.0 / std::cos(dec * std::numbers::pi / 180.0), limit, sky);
}

// The Dec aim (degrees) whose miss from a Dec read of 0.0 is exactly `limit` arcsec.
double dec_aim_missing_by(double limit) {
    return exactly_at(limit / 3600.0, limit, [](double dec) { return std::abs(dec - 0.0) * 3600.0; });
}

// The aims whose distance on the sky from RA 0.0, Dec 0.0 is exactly kLandingFarMissArcsec (#4147).
double far_aim_ra() {
    return exactly_at(600.0 / 54000.0, 600.0,
                      [](double ra) { return alpacacore::util::landing_miss_arcsec({0.0, 0.0}, {ra, 0.0}); });
}
double far_aim_dec() {
    return exactly_at(600.0 / 3600.0, 600.0,
                      [](double dec) { return alpacacore::util::landing_miss_arcsec({0.0, 0.0}, {0.0, dec}); });
}

// A timed move's reach as the driver computes it, at use_fast_guide_rate()'s rate.
double fast_nudge_reach_arcsec() { return 8.0 * (15.0 / 3600.0) * 3600.0; }

// Lands GOTO n (0-based) at raw RA 0 when it is sent the aim `ra`.
void land_ra_at_zero(LandingOffsetHandset& st, std::size_t n, double ra) {
    st.ra_offset_counts.store(0);
    st.ra_scripted.store(true);
    st.ra_offset_script[n].store((kCountsMask + 1 - counts_of_hours(ra)) & kCountsMask);
}

struct ExactLandingRig {
    alpacacore::test::FakeTaskClock clock;
    std::shared_ptr<LandingOffsetHandset> st = std::make_shared<LandingOffsetHandset>();
    std::unique_ptr<alpacacore::test::FakeMountServer> server;
    std::unique_ptr<alpacacore::TelescopeDriver> driver;
    ExactLandingRig() {
        st->attach(clock);
        st->ra_offset_counts.store(0);
    }
    // Connects after the case scripted the handset, then slews to (ra, dec) and returns what the slew threw.
    std::string slew(double ra, double dec) {
        server = std::make_unique<alpacacore::test::FakeMountServer>(responder(st));
        REQUIRE(server->ok());
        driver = make_driver(server->port(), clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        use_fast_guide_rate(*driver);
        try {
            run_virtual(clock, [&] { driver->slew_to_coordinates(ra, dec); });
        } catch (const std::exception& ex) {
            return ex.what();
        }
        return {};
    }
    ~ExactLandingRig() {
        if (driver) driver->set_connected(false);
    }
    ExactLandingRig(const ExactLandingRig&) = delete;
    ExactLandingRig& operator=(const ExactLandingRig&) = delete;
};

}  // namespace

TEST_CASE("SynScan GOTO landing - a landing exactly 3 arcsec off on either axis is on target (#880)",
          "[synscan][telescope][goto-landing]") {
    ExactLandingRig rig;
    LandingWarnCounter warns;
    double ra = kTargetRa;
    double dec = kTargetDec;
    SECTION("RA, on the sky") {
        dec = 0.0;
        ra = ra_aim_missing_by(3.0, dec);
        land_ra_at_zero(*rig.st, 0, ra);
    }
    SECTION("Dec") {
        dec = dec_aim_missing_by(3.0);
        rig.st->dec_scripted.store(true);
        rig.st->dec_offset_script[0].store(-counts_of_degrees(dec));
    }
    CHECK(rig.slew(ra, dec).empty());
    CHECK(rig.st->goto_count.load() == 1);
    CHECK(rig.st->nudge_starts.load() == 0);
    CHECK(warns.warns.load() == 0);  // landed at once, not after the refinement passes ran out
}

TEST_CASE(
    "SynScan GOTO landing - a landing exactly 600 arcsec off on either axis gets an aimed re-GOTO and not a repeat",
    "[synscan][telescope][goto-landing][goto-safety]") {
    ExactLandingRig rig;
    double ra = kTargetRa;
    double dec = kTargetDec;
    bool ra_axis = false;
    SECTION("RA, on the sky") {
        ra_axis = true;
        dec = 0.0;
        ra = far_aim_ra();
        land_ra_at_zero(*rig.st, 0, ra);
        // The re-GOTO is aimed 600" past the target; it lands on the target.
        rig.st->ra_offset_script[1].store((counts_of_hours(ra) + kCountsMask + 1 - counts_of_hours(2.0 * ra)) &
                                          kCountsMask);
    }
    SECTION("Dec") {
        dec = far_aim_dec();
        ra = 0.0;  // read back with no rounding, so the miss is the Dec miss alone
        land_ra_at_zero(*rig.st, 0, ra);
        rig.st->dec_scripted.store(true);
        rig.st->dec_offset_script[0].store(-counts_of_degrees(dec));
        rig.st->dec_offset_script[1].store(counts_of_degrees(dec) - counts_of_degrees(2.0 * dec));
    }
    CHECK(rig.slew(ra, dec).empty());
    REQUIRE(rig.st->goto_count.load() == 2);
    // Not the #1105 far-miss repeat to the same target: the residual aims the second GOTO.
    if (ra_axis) {
        CHECK(rig.st->commanded_ra[1].load() == counts_of_hours(2.0 * ra));
    } else {
        CHECK(rig.st->commanded_dec[1].load() == static_cast<uint32_t>(counts_of_degrees(2.0 * dec)));
    }
}

TEST_CASE("SynScan GOTO landing - a residual exactly a timed move's reach is finished by the move and not a re-GOTO",
          "[synscan][telescope][goto-landing]") {
    ExactLandingRig rig;
    const double reach = fast_nudge_reach_arcsec();
    double ra = kTargetRa;
    double dec = kTargetDec;
    SECTION("RA") {
        dec = 0.0;
        ra = ra_aim_missing_by(reach, dec);
        land_ra_at_zero(*rig.st, 0, ra);
    }
    SECTION("Dec") {
        dec = dec_aim_missing_by(reach);
        rig.st->dec_scripted.store(true);
        rig.st->dec_offset_script[0].store(-counts_of_degrees(dec));
    }
    CHECK(rig.slew(ra, dec).empty());
    CHECK(rig.st->goto_count.load() == 1);
    CHECK(rig.st->nudge_starts.load() >= 1);
}

// RA exactly 3" off on the sky is on target: a round that Dec drives neither moves the RA aim, nor nudges RA, nor (near
// the pole, where the RA axis error is far past a timed move's reach) sends a re-GOTO for RA.
TEST_CASE("SynScan GOTO landing - RA exactly 3 arcsec off on the sky is left alone while Dec is finished",
          "[synscan][telescope][goto-landing]") {
    ExactLandingRig rig;
    SECTION("a Dec residual past a timed move's reach keeps the RA aim of the re-GOTO") {
        const double ra = ra_aim_missing_by(3.0, 0.0);
        land_ra_at_zero(*rig.st, 0, ra);
        land_ra_at_zero(*rig.st, 1, ra);
        rig.st->dec_scripted.store(true);
        rig.st->dec_offset_script[0].store(3884);  // 300"
        rig.st->dec_offset_script[1].store(3884);  // the re-GOTO is aimed 300" south and lands on the target
        CHECK(rig.slew(ra, 0.0).empty());
        REQUIRE(rig.st->goto_count.load() == 2);
        CHECK(rig.st->commanded_ra[1].load() == rig.st->commanded_ra[0].load());
    }
    SECTION("a Dec residual inside a timed move's reach is finished by a Dec move alone") {
        const double ra = ra_aim_missing_by(3.0, 0.0);
        land_ra_at_zero(*rig.st, 0, ra);
        rig.st->dec_scripted.store(true);
        rig.st->dec_offset_script[0].store(129);  // 10"
        CHECK(rig.slew(ra, 0.0).empty());
        CHECK(rig.st->goto_count.load() == 1);
        CHECK(rig.st->nudge_starts.load() == 1);  // the Dec move; RA is not nudged
    }
    SECTION("near the pole an RA axis error past a timed move's reach sends no re-GOTO") {
        constexpr double kDec = 89.0;  // cos(89) puts the 3" on the sky at 172" of RA axis
        const double ra = ra_aim_missing_by(3.0, kDec);
        land_ra_at_zero(*rig.st, 0, ra);
        rig.st->dec_scripted.store(true);
        rig.st->dec_offset_script[0].store(129);  // 10"
        CHECK(rig.slew(ra, kDec).empty());
        CHECK(rig.st->goto_count.load() == 1);
        CHECK(rig.st->nudge_starts.load() == 1);
    }
}

// The origin is the polled frame at the GOTO's start: a frame older than its freshness bound gives none, and the
// previous GOTO's origin must not stand in for it.
TEST_CASE("SynScan GOTO safety - a GOTO started from a stale frame has no origin and is not repeated (#2763)",
          "[synscan][telescope][goto-landing][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_counts.store(0);
    st->ra_scripted.store(true);
    st->ra_offset_script[1].store(kFarMissCounts);  // the second GOTO ends 49' off
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    // The first GOTO starts from a fresh frame: its origin (6 h, 22.5 deg) is far from the second GOTO's aim.
    auto idle = parked_threads(clock);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, kTargetDec));
    REQUIRE(wait_async_slew(clock, *driver, idle).empty());
    CHECK(st->goto_count.load() == 1);

    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    advance_idle(clock, std::chrono::seconds(4));  // the paused poll's frame is now older than its 3 s freshness bound
    idle = parked_threads(clock);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, -30.0));
    const std::string error = wait_async_slew(clock, *driver, idle);

    CHECK(error.find("not repeated") != std::string::npos);
    CHECK(st->goto_count.load() == 2);
    driver->set_connected(false);
}

namespace {

// A GOTO that stays in progress for 6 s, started asynchronously. Every stop path below must return at once
// while the async slew task is still waiting on the handset (the Platform 7 Disconnect budget is 5 s).
constexpr auto kStopBudget = std::chrono::milliseconds(1500);

struct LongGoto {
    std::shared_ptr<LandingOffsetHandset> st = std::make_shared<LandingOffsetHandset>();
    std::unique_ptr<alpacacore::test::FakeMountServer> server;
    std::unique_ptr<alpacacore::TelescopeDriver> driver;

    LongGoto() {
        st->goto_ms.store(6000);
        server = std::make_unique<alpacacore::test::FakeMountServer>(responder(st));
        REQUIRE(server->ok());
        driver = alpacacore::vendor::synscan::create_synscan_telescope(0, endpoint(server->port()),
                                                                       alpacacore::vendor::synscan::SynScanVersion::V4);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, kTargetDec));
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        REQUIRE(st->goto_count.load() == 1);
    }
};

}  // namespace

// A status tick held inside its sample (after its exchanges, before its publish) while an async GOTO lands: the
// landing hunt waits for such a tick so its reads do not queue behind it, and that wait must stay bounded.
struct HuntBehindHeldTick {
    alpacacore::test::FakeTaskClock clock;
    std::shared_ptr<LandingOffsetHandset> st = std::make_shared<LandingOffsetHandset>();
    alpacacore::test::FakeMountServer server{responder(st)};
    std::unique_ptr<alpacacore::TelescopeDriver> driver;
    std::promise<void> release;
    std::shared_future<void> released = release.get_future().share();
    std::atomic<bool> entered{false};
    std::thread tick;
    // Releases and joins the held tick on every exit, a REQUIRE that throws out of the constructor included.
    struct Joiner {
        std::promise<void>& release;
        std::thread& tick;
        ~Joiner() {
            try {
                release.set_value();
            } catch (const std::future_error&) {  // NOLINT(bugprone-empty-catch): already released
            }
            if (tick.joinable()) tick.join();
        }
    } joiner{release, tick};

    HuntBehindHeldTick() {
        st->attach(clock);
        REQUIRE(server.ok());
        driver = make_driver(server.port(), clock);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        namespace sc = alpacacore::vendor::synscan;
        sc::set_status_poll_paused_for_testing(*driver, true);  // only the held tick below samples
        sc::seams_for_testing(*driver).status_poll_after_sample.set([this] {
            entered = true;
            (void)released.wait_for(std::chrono::seconds(10));
        });
        tick = std::thread([this] { (void)sc::poll_status_now_for_testing(*driver); });
        const auto deadline = Clock::now() + std::chrono::seconds(5);
        while (!entered.load() && Clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        REQUIRE(entered.load());
        const auto started = clock.now();
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, kTargetDec));
        // The slew loop reports Slewing through the driver's 8 s start window whatever the handset says, waiting on
        // this clock between re-reads; the landing hunt waits for the held tick in 2 ms sleeps on the same clock, and
        // the paused status poll waits on neither, so the hunt is the only waiter once the window has ended.
        // step_virtual() waits for a woken task to park again, which a hunt sleeping in 2 ms steps does only after
        // each advance, so the clock is advanced by hand across the end of the window and the slew loop's last
        // 250 ms re-read.
        while (clock.now() - started < std::chrono::milliseconds(7900)) {
            step_virtual(clock);
        }
        while (clock.now() - started < std::chrono::milliseconds(8600)) {
            clock.advance(kVirtualStep);
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(2)));  // the hunt, sleeping out the held tick
    }

    ~HuntBehindHeldTick() { driver->set_connected(false); }
};

TEST_CASE("SynScan GOTO landing - the hunt reads past a held status tick once its wait bound runs out (#1247)",
          "[synscan][telescope][goto-landing]") {
    HuntBehindHeldTick h;
    // The slew-end measurement is already read; the next precise read is the hunt's. The tick stays held for 10 s,
    // and past the 1.5 s bound the hunt reads anyway.
    const int before = h.st->position_reads.load();
    const auto until = Clock::now() + std::chrono::seconds(3);
    while (h.st->position_reads.load() == before && Clock::now() < until) {
        h.clock.advance(kVirtualStep);
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    CHECK(h.st->position_reads.load() > before);
}

// The hunt waits for a probe inside its exchanges with mutex_ released (decision 0016 point 2), so a getter that takes
// mutex_ is not held up by it. Each getter runs on its own thread: with the lock held across the wait the thread
// blocks until the wait bound (1.5 s) or a clock step ends it, and the case still ends.
TEST_CASE("SynScan GOTO landing - getters stay in budget while the hunt waits on a held status tick",
          "[synscan][telescope][goto-landing]") {
    HuntBehindHeldTick h;
    const std::vector<std::pair<const char*, std::function<void()>>> getters = {
        {"Tracking", [&] { (void)h.driver->get_tracking(); }},
        {"GuideRate", [&] { (void)h.driver->get_guide_rate(); }},
        {"AtPark", [&] { (void)h.driver->get_at_park(); }},
        {"IsPulseGuiding", [&] { (void)h.driver->get_is_pulse_guiding(); }},
        {"RightAscension", [&] { (void)h.driver->get_right_ascension(); }},
    };
    for (const auto& [name, read] : getters) {
        CAPTURE(name);
        std::atomic<bool> done{false};
        const auto started = Clock::now();
        std::thread caller([&] {
            try {
                read();
            } catch (const alpacacore::AlpacaException&) {  // NOLINT(bugprone-empty-catch): an answer too
            }
            done = true;
        });
        while (!done.load() && Clock::now() - started < std::chrono::milliseconds(500)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        const bool in_budget = done.load();
        while (!done.load()) {
            h.clock.advance(kVirtualStep);  // lets a mutated driver's wait end so the case can finish
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        caller.join();
        CHECK(in_budget);
    }
}

TEST_CASE("SynScan GOTO landing - a new slew while the hunt waits on a held status tick starts at once (#1247)",
          "[synscan][telescope][goto-landing]") {
    HuntBehindHeldTick h;
    // The new initiator cancels and reaps the landing task; the cancel must end the hunt's wait, not the bound.
    const auto t0 = Clock::now();
    REQUIRE_NOTHROW(h.driver->slew_to_coordinates_async(kTargetRa + 0.5, kTargetDec));
    CHECK(Clock::now() - t0 < std::chrono::milliseconds(1000));  // under the 1.5 s bound
}

TEST_CASE("SynScan GOTO landing - Disconnect during an async GOTO returns at once (#880)",
          "[synscan][telescope][goto-landing]") {
    LongGoto g;
    const auto t0 = Clock::now();
    g.driver->set_connected(false);
    CHECK(Clock::now() - t0 < kStopBudget);
}

TEST_CASE("SynScan GOTO landing - MoveAxis during an async GOTO returns at once (#880)",
          "[synscan][telescope][goto-landing]") {
    LongGoto g;
    const auto t0 = Clock::now();
    try {
        g.driver->move_axis(0, 1.0);
    } catch (const alpacacore::AlpacaException&) {
        // the call may refuse the rate; only its latency is under test
    }
    CHECK(Clock::now() - t0 < kStopBudget);
    g.driver->set_connected(false);
}

TEST_CASE("SynScan GOTO landing - a second async slew replaces a waiting one at once (#880)",
          "[synscan][telescope][goto-landing]") {
    LongGoto g;
    const auto t0 = Clock::now();
    REQUIRE_NOTHROW(g.driver->slew_to_coordinates_async(kTargetRa + 1.0, kTargetDec));
    CHECK(Clock::now() - t0 < kStopBudget);
    g.driver->set_connected(false);
}

TEST_CASE("SynScan GOTO landing - destroying the driver during an async GOTO returns at once (#880)",
          "[synscan][telescope][goto-landing]") {
    LongGoto g;
    const auto t0 = Clock::now();
    g.driver.reset();
    CHECK(Clock::now() - t0 < kStopBudget);
}

// The handset's own RA after its motor speed is brought up to now, as a signed count difference from `from`.
int32_t ra_counts_since(LandingOffsetHandset& st, uint32_t from) {
    int32_t delta = static_cast<int32_t>((st.ra_now() - from) & kCountsMask);
    if (delta > static_cast<int32_t>(kCountsMask / 2)) delta -= static_cast<int32_t>(kCountsMask + 1);
    return delta;
}

// The true pointing error after a landing, from the fake's RA rather than the driver's report of it.
double true_ra_error_arcsec(LandingOffsetHandset& st, double target_hours) {
    const auto target = static_cast<uint32_t>(std::lround(target_hours / 24.0 * (kCountsMask + 1.0))) & kCountsMask;
    return std::abs(ra_counts_since(st, target)) / kCountsPerArcsec;
}

// The status poll waits its period on the clock for good, so a waiter alone does not say the pulse's stop timer has
// parked, and a clock advanced before it has would end the pulse late: wait until the clock is quiet, which counts the
// timer's body from its start.
void wait_pulse_done(alpacacore::test::FakeTaskClock& clock, alpacacore::TelescopeDriver& driver) {
    REQUIRE(clock.wait_for_quiescent(std::chrono::seconds(5)));
    const auto deadline = Clock::now() + kRealLimit;
    while (driver.get_is_pulse_guiding() && Clock::now() < deadline) {
        // The flag also clears by a clock read once the pulse's completion delay has passed, with no task parked.
        if (!step_virtual(clock)) clock.advance(kVirtualStep);
    }
}

TEST_CASE("SynScan PulseGuide - a west RA pulse lowers RA and an east one raises it, in either hemisphere (#1030)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    // On the handset a variable-rate P slew is the RA motor's own speed, not an offset from tracking (rig,
    // 2026-10-13: a 2 s west pulse at 7.5"/s moved RA 50.6" EAST, an east one 19.3" east). A pulse therefore runs
    // the motor westward at sidereal + guide rate (west) or sidereal - guide rate (east) and hands back to tracking.
    const bool southern = GENERATE(false, true);
    CAPTURE(southern);
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->southern.store(southern);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    // The case measures the motor over virtual seconds; a status poll tick sharing the wrapper with the pulse's stop
    // would add real-time jitter to that count.
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    driver->set_tracking(true);
    driver->set_guide_rate(alpacacore::GuideRate{7.5 / 3600.0, 7.5 / 3600.0});
    const double expected_counts = 7.5 * kCountsPerArcsec;  // 1 s at 7.5"/s
    const double tolerance_counts = 1.5 * kCountsPerArcsec;

    uint32_t before = st->ra_now();
    driver->pulse_guide(3, 1000);  // West
    wait_pulse_done(clock, *driver);
    advance_idle(clock, std::chrono::milliseconds(300));  // tracking again: RA must stay put
    const int32_t west = ra_counts_since(*st, before);
    CHECK(std::abs(west + expected_counts) < tolerance_counts);

    before = st->ra_now();
    driver->pulse_guide(2, 1000);  // East
    wait_pulse_done(clock, *driver);
    advance_idle(clock, std::chrono::milliseconds(300));
    const int32_t east = ra_counts_since(*st, before);
    CHECK(std::abs(east - expected_counts) < tolerance_counts);
    driver->set_connected(false);
}

TEST_CASE("SynScan MoveAxis - stopping the RA axis while tracking resumes tracking (#1030)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    // A variable-rate P slew replaces tracking on the handset, so a plain stop leaves the RA motor stopped and RA
    // running away at the sidereal rate while Tracking still reads true. ASCOM resumes the tracking rate when
    // MoveAxis stops.
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_tracking(true);

    driver->move_axis(0, 0.01);
    advance_idle(clock, std::chrono::milliseconds(200));
    driver->move_axis(0, 0.0);
    const uint32_t stopped_at = st->ra_now();
    advance_idle(clock, std::chrono::milliseconds(1000));
    CHECK(std::abs(ra_counts_since(*st, stopped_at)) < 0.5 * kCountsPerArcsec);  // not 15" a second
    CHECK(driver->get_tracking());
    driver->set_connected(false);
}

TEST_CASE("SynScan MoveAxis - an RA jog after a landing drops the last known RA (#1030)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    // The last known RA picks the side of the handset's tick for a read inside its uncertainty. A jog of 7.5" to
    // 22.5" leaves the true RA nearer the stale landing's one-second neighbour than the landing itself, so a stale
    // value turns every read for the rest of the anchor window one second of RA (15") wrong.
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->sawtooth.store(true);
    st->sawtooth_epoch.store(st->now().time_since_epoch().count());
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }));
    REQUIRE(true_ra_error_arcsec(*st, kTargetRa) < 3.0);

    // About 15" east: on the fake's motor model a westward speed of -14.4"/s raises RA at 29.4"/s.
    const double westward_code_rate = -14.4 / 3600.0;
    driver->move_axis(0, westward_code_rate);
    advance_idle(clock, std::chrono::milliseconds(500));
    driver->move_axis(0, 0.0);
    const double jog_arcsec = true_ra_error_arcsec(*st, kTargetRa);
    REQUIRE(jog_arcsec > 8.0);
    REQUIRE(jog_arcsec < 22.0);

    const auto ra_counts = st->ra_now();
    const double true_ra_hours = ra_counts / (kCountsMask + 1.0) * 24.0;
    for (const double phase : {0.15, 0.5, 0.9}) {
        advance_to_sawtooth_phase(clock, *st, phase);
        CAPTURE(phase);
        CHECK(ra_error_arcsec(*driver, true_ra_hours) < 3.0);
    }
    driver->set_connected(false);
}

TEST_CASE("SynScan PulseGuide - a refused RA pulse timer start drops the last known RA (#1030)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    // As the jog case above: 15" of motion leaves the true RA nearer the stale landing's one-second neighbour, so a
    // last known RA kept past the refused pulse's stop and tracking restore turns the reads one second of RA wrong.
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->sawtooth.store(true);
    st->sawtooth_epoch.store(st->now().time_since_epoch().count());
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }));
    REQUIRE(true_ra_error_arcsec(*st, kTargetRa) < 3.0);

    st->move_ra(static_cast<uint32_t>(std::lround(kCountsPerSecondOfRa)));  // 15 arcsec of keypad motion
    const double moved_arcsec = true_ra_error_arcsec(*st, kTargetRa);
    REQUIRE(moved_arcsec > 8.0);
    REQUIRE(moved_arcsec < 22.0);
    alpacacore::vendor::synscan::seams_for_testing(*driver).pulse_spawn.set([](std::function<void()>) -> std::thread {
        throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again));
    });
    CHECK_THROWS_AS(driver->pulse_guide(2, 1000), alpacacore::AlpacaException);

    const double true_ra_hours = st->ra_now() / (kCountsMask + 1.0) * 24.0;
    for (const double phase : {0.15, 0.5, 0.9}) {
        advance_to_sawtooth_phase(clock, *st, phase);
        CAPTURE(phase);
        CHECK(ra_error_arcsec(*driver, true_ra_hours) < 3.0);
    }
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO landing - an AbortSlew that restores tracking drops the last known RA (#1030)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    // As the jog case above: 15" of keypad motion leaves the true RA nearer the stale landing's one-second neighbour,
    // so a last known RA kept past AbortSlew's stop and tracking restore turns the reads one second of RA wrong.
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->sawtooth.store(true);
    st->sawtooth_epoch.store(st->now().time_since_epoch().count());
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }));
    REQUIRE(true_ra_error_arcsec(*st, kTargetRa) < 3.0);
    REQUIRE(driver->get_tracking());  // AbortSlew restores the mode after its RA stop

    st->ignore_nudges.store(true);                                          // the RA stop must not make the fake drift
    st->move_ra(static_cast<uint32_t>(std::lround(kCountsPerSecondOfRa)));  // 15 arcsec of keypad motion
    const double moved_arcsec = true_ra_error_arcsec(*st, kTargetRa);
    REQUIRE(moved_arcsec > 8.0);
    REQUIRE(moved_arcsec < 22.0);
    REQUIRE_NOTHROW(driver->abort_slew());  // nothing moving: the stops and the restore, no verify

    const double true_ra_hours = st->ra_now() / (kCountsMask + 1.0) * 24.0;
    for (const double phase : {0.15, 0.5, 0.9}) {
        advance_to_sawtooth_phase(clock, *st, phase);
        CAPTURE(phase);
        CHECK(ra_error_arcsec(*driver, true_ra_hours) < 3.0);
    }
    driver->set_connected(false);
}

// A read inside the handset tick's uncertainty can land one second of RA either side; the last known RA picks the side.
// An RA pulse end moves that reference to the pulse estimate, so reads on both sides of the tick stay right.
TEST_CASE("SynScan PulseGuide - an RA pulse end moves the readback reference to the pulse estimate (#1030)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->sawtooth_epoch.store(st->now().time_since_epoch().count());
    st->sawtooth.store(true);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); });

    driver->pulse_guide(2, 500);  // East: 7.5 arcsec
    wait_pulse_done(clock, *driver);
    advance_idle(clock, std::chrono::milliseconds(4500));  // the pulse estimate's override is over
    const double true_ra = st->ra_now() / (kCountsMask + 1.0) * 24.0;
    const auto epoch = st->sawtooth_epoch.load();
    for (const auto& [shift_ms, phase] : {std::pair{150, 0.96}, std::pair{-150, 0.04}}) {
        st->sawtooth_epoch.store(epoch + Clock::duration(std::chrono::milliseconds(shift_ms)).count());
        advance_to_sawtooth_phase(clock, *st, phase);
        CAPTURE(phase);
        CHECK(ra_error_arcsec(*driver, true_ra) < 5.0);
    }
    driver->set_connected(false);
}

TEST_CASE("SynScan PulseGuide - an intervening keypad slew invalidates the old readback reference",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_counts = 0;
    st->sawtooth = true;
    st->sawtooth_epoch = clock.now().time_since_epoch().count();
    std::atomic<bool> keypad_busy{false};
    auto reply = responder(st);
    alpacacore::test::FakeMountServer server([&](const std::string& command) -> std::string {
        if (command == "L" && keypad_busy) return "1#";
        return reply(command);
    });
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); });
    driver->set_guide_rate(alpacacore::GuideRate{0.0, 7.5 / 3600.0});
    driver->pulse_guide(2, 1000);  // the RA timer runs while the motor keeps sidereal speed
    keypad_busy = true;
    alpacacore::test::require_alpaca_error([&] { driver->pulse_guide(0, 100); },
                                           alpacacore::AlpacaError::InvalidOperation);
    st->move_ra(static_cast<uint32_t>(std::lround(kCountsPerSecondOfRa)));  // 15 arcsec of keypad motion
    keypad_busy = false;
    // Variable-rate writes are blind; fail the write itself so it cannot publish a new guide estimate.
    alpacacore::test::SendFaultGuard<alpacacore::vendor::synscan::SynScanProtocolWrapper> reject_dec(
        EHOSTUNREACH, [](const std::string& command) { return is_dec_rate(command) && !is_dec_rate_stop(command); });
    reject_dec.arm();
    alpacacore::test::require_alpaca_error([&] { driver->pulse_guide(0, 100); },
                                           alpacacore::AlpacaError::DriverException);
    CHECK(reject_dec.failed() == 1);
    wait_pulse_done(clock, *driver);
    advance_to_sawtooth_phase(clock, *st, 0.5);
    alpacacore::vendor::synscan::poll_status_now_for_testing(*driver);
    const double true_ra = st->ra_now() / (kCountsMask + 1.0) * 24.0;
    CHECK(ra_error_arcsec(*driver, true_ra) < 2.0);
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO landing - a superseded synchronous landing move leaves the newer MoveAxis running (#1030)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    // A synchronous slew's landing move sleeps with no cancel; a client that aborts and jogs meanwhile owns the
    // axis, so the move must not end it when it wakes.
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    driver->set_guide_rate(alpacacore::GuideRate{7.5 / 3600.0, 7.5 / 3600.0});  // the 29" RA residual: ~3.9 s

    std::atomic<bool> slew_done{false};
    std::thread slew([&] {
        try {
            driver->slew_to_coordinates(kTargetRa, kTargetDec);
        } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): superseded by the abort
            // superseded by the abort
        }
        slew_done.store(true);
    });
    ScopedJoin slew_join{slew, [&] { release_until(clock, slew_done); }};
    const auto deadline = Clock::now() + kRealLimit;
    while (st->nudge_starts.load() < 1 && Clock::now() < deadline) {
        step_virtual(clock);
    }
    REQUIRE(st->nudge_starts.load() >= 1);
    advance_idle(clock, std::chrono::milliseconds(300));
    alpacacore::test::abort_slew_stepping(clock, *driver);  // verified on the task clock (#2412)
    driver->move_axis(0, 0.5);
    while (!slew_done.load()) {
        step_virtual(clock);
    }
    slew.join();
    advance_idle(clock, std::chrono::milliseconds(200));
    CHECK(std::abs(st->ra_motor_speed() - 0.5 * 3600.0) < 1.0);  // the jog still runs
    driver->move_axis(0, 0.0);
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO landing - an Alt-Az mount finishes its landing with re-GOTOs, not axis moves (#1030)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    // The landing residual is in RA/Dec; on an Alt-Az mount the motor axes are azimuth and altitude, so the timed
    // moves (and the sidereal base rate of the RA motor model) do not apply. The residual-aimed re-GOTO does.
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->model_id.store(128);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE(driver->get_alignment_mode() == alpacacore::AlignmentMode::AltAz);
    use_fast_guide_rate(*driver);

    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }));

    CHECK(st->nudge_starts.load() == 0);
    CHECK(st->goto_count.load() >= 2);
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO landing - the re-GOTO after a far-miss repeat is aimed by the repeat's residual alone (#1120)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    // Alt-Az: every landing round is a re-GOTO. GOTO 1 lands 386" off in RA and 77" in Dec (past the RA tolerance, so
    // the carried RA aim moves too), so GOTO 2 is aimed by those residuals; GOTO 2 then misses 49' in RA, so GOTO 3
    // repeats the target; GOTO 3 lands 39" off in RA and Dec. GOTO 4 must be the target corrected by that 39" alone,
    // not by GOTO 1's miss as well, on both axes.
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->model_id.store(128);
    st->dec_offset_script[0].store(1000);
    st->dec_offset_script[2].store(500);
    st->dec_scripted.store(true);
    st->ra_offset_script[0].store(5000);
    st->ra_offset_script[1].store(kFarMissCounts);
    st->ra_offset_script[2].store(500);
    st->ra_scripted.store(true);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    REQUIRE(driver->get_alignment_mode() == alpacacore::AlignmentMode::AltAz);
    use_fast_guide_rate(*driver);

    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }));

    REQUIRE(st->goto_count.load() >= 4);
    const auto target_dec = static_cast<int32_t>(st->commanded_dec[0].load());
    CHECK(st->commanded_ra[2].load() == st->commanded_ra[0].load());  // the repeat aims at the target
    CHECK(static_cast<int32_t>(st->commanded_dec[2].load()) == target_dec);
    // GOTO 3 landed 500 counts east of the target in RA too, so GOTO 4 aims about 500 counts west of it. The RA
    // readback is quantised to the handset's one-second ticks, hence the margin; GOTO 1's 5000 counts, carried over,
    // would put the aim 5000 counts further west.
    CHECK(std::abs(static_cast<int32_t>(st->commanded_ra[3].load()) -
                   (static_cast<int32_t>(st->commanded_ra[0].load()) - 500)) <= 1500);
    // GOTO 3 landed 500 counts above the target, so GOTO 4 aims 500 counts below it (one count of rounding).
    CHECK(std::abs(static_cast<int32_t>(st->commanded_dec[3].load()) - (target_dec - 500)) <= 2);
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO landing - the RA landing move converges in either hemisphere (#1030)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    // Rig, 2026-10-13: the RA landing moves ran the motor the wrong way and the landing ended 113" off after three
    // passes. Checked against the fake's own RA, not the driver's report of it.
    const bool southern = GENERATE(false, true);
    CAPTURE(southern);
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->southern.store(southern);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    LandingWarnCounter warns;

    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }));

    CHECK(true_ra_error_arcsec(*st, kTargetRa) < 3.0);
    CHECK(warns.warns.load() == 0);
    CHECK(st->goto_count.load() == 1);
    driver->set_connected(false);
}

// #4185: rig, 2026-12-28 (EQM-35 Pro handset): GOTOs at Dec -89 to -89.75 landed; at -89.9 and -90 the handset drove
// the Dec axis away from the pole.
TEST_CASE("SynScan GOTO safety - a GOTO closer than 0.25 degrees to a pole is refused and nothing is sent (#4185)",
          "[synscan][telescope][goto-safety]") {
    const double dec = GENERATE(90.0, 89.76, -89.76, -89.9, -90.0);
    CAPTURE(dec);
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    // Not connected: the mount's geometry is unknown, so the connection check comes first.
    alpacacore::test::require_alpaca_error([&] { driver->slew_to_coordinates(kTargetRa, dec); },
                                           alpacacore::AlpacaError::NotConnected);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    const auto refused = [&](auto&& slew) {
        alpacacore::test::require_alpaca_error(slew, alpacacore::AlpacaError::InvalidValue);
        CHECK_FALSE(driver->get_slewing());
        CHECK(st->goto_count.load() == 0);
    };
    // On the virtual clock, so a driver that sends the GOTO ends the case instead of waiting for it.
    refused([&] { run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, dec); }); });
    refused([&] { driver->slew_to_coordinates_async(kTargetRa, dec); });
    driver->set_target_right_ascension(kTargetRa);
    driver->set_target_declination(dec);
    refused([&] { run_virtual(clock, [&] { driver->slew_to_target(); }); });
    refused([&] { driver->slew_to_target_async(); });
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO safety - a GOTO refused at the pole leaves the slew in flight running (#4185)",
          "[synscan][telescope][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));

    auto idle = parked_threads(clock);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, kTargetDec));
    alpacacore::test::require_alpaca_error([&] { driver->slew_to_coordinates_async(kTargetRa, -90.0); },
                                           alpacacore::AlpacaError::InvalidValue);
    CHECK(driver->get_slewing());
    CHECK(wait_async_slew(clock, *driver, idle).empty());
    CHECK(st->goto_count.load() == 1);
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO safety - the re-GOTO aim stops at Dec +/-89.75, and an Alt-Az mount may go to the pole (#4185)",
          "[synscan][telescope][goto-safety]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    const auto commanded = [&](std::size_t n) {
        return static_cast<int32_t>(st->commanded_dec[n].load() << 8U) * 360.0 / 4294967296.0;
    };
    SECTION("equatorial: a landing 300 arcsec short of Dec -89.7 would aim at -89.78") {
        st->southern.store(true);
        st->dec_scripted.store(true);
        st->dec_offset_script[0].store(3884);  // 300", past a timed move's reach
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, -89.7); }));
        REQUIRE(st->goto_count.load() == 2);
        CHECK(commanded(1) == Catch::Approx(-89.75).margin(0.0001));
    }
    SECTION("Alt-Az") {
        st->model_id.store(128);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, 90.0));
        REQUIRE(alpacacore::test::wait_until([&] { return st->goto_count.load() == 1; }, std::chrono::seconds(5)));
        CHECK(commanded(0) == Catch::Approx(90.0).margin(0.0001));
    }
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO landing - a Dec residual near the pole is finished by a timed move, not a re-GOTO (#3203)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->southern.store(true);
    st->ra_offset_script[0].store(6475);  // 500" of RA axis; times cos(89.75 degrees) it is 2.2" on the sky
    st->ra_scripted.store(true);
    st->dec_offset_script[0].store(129);  // 10" of Dec: inside a timed move's reach
    st->dec_scripted.store(true);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    LandingWarnCounter warns;

    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, -89.75); }));

    CHECK(st->goto_count.load() == 1);  // the RA axis miss does not send a re-GOTO
    CHECK(st->nudge_count.load() >= 1);
    CHECK(warns.warns.load() == 0);
    CHECK(dec_error_arcsec(*driver, -89.75) < 3.0);
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO landing - near the pole an RA axis miss inside the tolerance on the sky is not chased (#3203)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->southern.store(true);
    st->ra_offset_counts.store(6475);  // 500" of RA axis; times cos(89.75 degrees) it is 2.2" on the sky
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    LandingWarnCounter warns;

    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, -89.75); }));

    CHECK(st->goto_count.load() == 1);
    CHECK(st->nudge_count.load() == 0);
    CHECK(warns.warns.load() == 0);
    driver->set_connected(false);
}

TEST_CASE("SynScan GOTO landing - the hunt waits for a poll tick that is inside its exchanges",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    // A tick parks after its exchanges with its sampling flag still up, as a slow link leaves it.
    std::atomic<bool> in_sample{false};
    std::atomic<bool> release{false};
    alpacacore::vendor::synscan::seams_for_testing(*driver).status_poll_after_sample.set([&] {
        in_sample.store(true);
        while (!release.load()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    });
    std::thread tick([&] { alpacacore::vendor::synscan::poll_status_now_for_testing(*driver); });
    ScopedJoin tick_join{tick, [&] { release.store(true); }};
    const auto real_deadline = Clock::now() + std::chrono::seconds(10);
    while (!in_sample.load() && Clock::now() < real_deadline) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    REQUIRE(in_sample.load());

    std::atomic<bool> done{false};
    std::thread slew([&] {
        try {
            driver->slew_to_coordinates(kTargetRa, kTargetDec);
        } catch (...) {
        }
        done.store(true);
    });
    // The GOTO ends and the hunt asks for the line: virtual time steps through the whole GOTO and the landing. The
    // hunt reads nothing while the tick holds the line, up to the 1.5 s bound, so a stretch of virtual time at least
    // the bound separates two precise reads that start once the GOTO ended: it lands on the handset's stopped status
    // (#3330), so a stretch that starts before it would only measure the GOTO.
    auto last_reads = st->position_reads.load();
    const auto slew_started = clock.now();
    auto last_change = slew_started;
    std::chrono::nanoseconds longest_gap{};
    const auto hold_until = Clock::now() + std::chrono::seconds(60);
    while (!done.load() && Clock::now() < hold_until) {
        step_virtual(clock);
        if (st->position_reads.load() != last_reads) {
            const auto goto_at = Clock::time_point(Clock::duration(st->first_goto_at.load()));
            if (st->goto_count.load() > 0 && last_change >= goto_at + std::chrono::milliseconds(st->goto_ms.load())) {
                longest_gap = std::max(longest_gap, clock.now() - last_change);
            }
            last_reads = st->position_reads.load();
            last_change = clock.now();
        }
    }
    CHECK(longest_gap >= std::chrono::milliseconds(1400));

    release.store(true);
    tick.join();
    const auto finish_deadline = Clock::now() + std::chrono::seconds(60);
    while (!done.load() && Clock::now() < finish_deadline) step_virtual(clock);
    CHECK(done.load());
    while (!done.load()) {
        clock.advance(std::chrono::hours(1));
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    slew.join();
    alpacacore::vendor::synscan::seams_for_testing(*driver).status_poll_after_sample.set(nullptr);
    driver->set_connected(false);
}

namespace {

// Virtual time one slew_to_coordinates takes, stepped to completion. With `poll_in_flight` a poll tick is parked
// between its sample and its publish for the whole slew, so probe_sampling_ stays set at every tick hunt.
// The paused status poll keeps its period wait on the clock for the whole slew, so a step counts only once the
// slew's own thread is parked beside it: a step taken while the driver is on the socket adds 10 ms of virtual time
// per loop turn, and a baseline whose poll was still on its connect cycle when the slew began spent 1 to 3 s of
// virtual time before its GOTO went out; on a loaded runner it measured 6 to 11 s more than the held run (#2049).
std::chrono::nanoseconds virtual_slew_duration(bool poll_in_flight) {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    std::mutex mutex;
    std::condition_variable cv;
    bool entered = false;
    bool release = false;
    std::thread poll;
    ScopedJoin poll_join{poll, [&] {
                             {
                                 std::lock_guard<std::mutex> lock(mutex);
                                 release = true;
                             }
                             cv.notify_all();
                         }};
    if (poll_in_flight) {
        alpacacore::vendor::synscan::seams_for_testing(*driver).status_poll_after_sample.set([&] {
            std::unique_lock<std::mutex> lock(mutex);
            entered = true;
            cv.notify_all();
            cv.wait_for(lock, std::chrono::seconds(60), [&] { return release; });
        });
        poll = std::thread([&] { alpacacore::vendor::synscan::poll_status_now_for_testing(*driver); });
        std::unique_lock<std::mutex> lock(mutex);
        REQUIRE(cv.wait_for(lock, std::chrono::seconds(10), [&] { return entered; }));
    }

    // The pause stops the next cycle, not one in flight: the poll parks on its period wait once that cycle ends.
    REQUIRE(clock.wait_for_waiters(1, std::chrono::seconds(10)));
    const std::size_t parked = clock.waiter_count();  // the paused poll's period wait
    const auto started = clock.now();
    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }, parked + 1));
    const auto elapsed = clock.now() - started;

    if (poll.joinable()) {
        {
            std::lock_guard<std::mutex> lock(mutex);
            release = true;
        }
        cv.notify_all();
        poll.join();
        alpacacore::vendor::synscan::seams_for_testing(*driver).status_poll_after_sample.set(nullptr);
    }
    driver->set_connected(false);
    return elapsed;
}

}  // namespace

TEST_CASE("SynScan GOTO landing - the tick hunt waits out a poll tick in flight on the task clock (#1403)",
          "[synscan][telescope][goto-landing]") {
    const auto baseline = virtual_slew_duration(false);
    const auto held = virtual_slew_duration(true);
    // Each hunt waits kPollSampleWaitBound (1500 ms) for the parked tick; the wait is virtual time, so it shows in
    // the clock. A wait on the steady clock would add no virtual time (and 1.5 s of real time).
    CAPTURE(baseline.count(), held.count());
    CHECK(held - baseline >= std::chrono::milliseconds(1400));
}

TEST_CASE("SynScan GOTO landing - an AbortSlew while the hunt waits for a poll tick in flight ends the hunt",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, 10000);  // longer than the 6 s the handset may hold the reply
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    // A tick parks after its exchanges with its sampling flag still up, so the hunt waits for it.
    std::mutex mutex;
    std::condition_variable cv;
    bool entered = false;
    bool release = false;
    std::thread poll;
    ScopedJoin poll_join{poll, [&] {
                             {
                                 std::lock_guard<std::mutex> lock(mutex);
                                 release = true;
                             }
                             cv.notify_all();
                         }};
    alpacacore::vendor::synscan::seams_for_testing(*driver).status_poll_after_sample.set([&] {
        std::unique_lock<std::mutex> lock(mutex);
        entered = true;
        cv.notify_all();
        cv.wait_for(lock, std::chrono::seconds(60), [&] { return release; });
    });
    poll = std::thread([&] { alpacacore::vendor::synscan::poll_status_now_for_testing(*driver); });
    {
        std::unique_lock<std::mutex> lock(mutex);
        REQUIRE(cv.wait_for(lock, std::chrono::seconds(10), [&] { return entered; }));
    }

    // The end measurement's reply is held. Once it is released and the slew's thread parks on the clock again, the
    // only thing left for it to wait on is the hunt's 2 ms slice behind the tick: no read, no later check to run
    // first. The abort then lands inside that wait, not before the hunt or after it.
    st->hold_e_after_goto.store(1);
    st->hold_e.store(true);
    const auto idle = parked_threads(clock);
    struct Gate {
        std::atomic<bool> armed{false};
        std::atomic<bool> waiting{false};
    };
    const auto gate = std::make_shared<Gate>();
    clock.set_before_block([gate, idle](const std::function<bool()>&) {
        if (gate->armed.load() && idle.count(std::this_thread::get_id()) == 0) gate->waiting.store(true);
    });
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, kTargetDec));
    const auto deadline = Clock::now() + kRealLimit;
    while (!st->e_held.load() && Clock::now() < deadline) {
        step_virtual(clock, 1, idle);
    }
    REQUIRE(st->e_held.load());
    gate->armed.store(true);
    st->hold_e.store(false);
    while (!gate->waiting.load() && Clock::now() < deadline) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    REQUIRE(gate->waiting.load());

    alpacacore::test::abort_slew_stepping(clock, *driver);
    CHECK_FALSE(driver->get_slewing());
    CHECK(st->goto_count.load() == 1);

    {
        std::lock_guard<std::mutex> lock(mutex);
        release = true;
    }
    cv.notify_all();
    poll.join();
    alpacacore::vendor::synscan::seams_for_testing(*driver).status_poll_after_sample.set(nullptr);
    run_virtual(clock, [&] { driver->set_connected(false); });
    clock.set_before_block(nullptr);
}

// The landing hunt inside its first precise read, the reply held on the handset: the hunt owns the line (its
// HuntHold is taken) and the wrapper mutex is busy, with the status poll paused so only a test-driven probe samples.
// The handset holds the hunt's first read (hold_e_after_goto).
struct HuntOnTheLine {
    alpacacore::test::FakeTaskClock clock;
    std::shared_ptr<LandingOffsetHandset> st = std::make_shared<LandingOffsetHandset>();
    alpacacore::test::FakeMountServer server{responder(st)};
    std::unique_ptr<alpacacore::TelescopeDriver> driver;
    std::thread probe;
    std::atomic<bool> probe_done{false};

    explicit HuntOnTheLine(int read_after_goto = 2) {
        st->attach(clock);
        st->sawtooth_epoch.store(st->now().time_since_epoch().count());
        st->sawtooth.store(true);
        st->hold_e.store(true);
        st->hold_e_after_goto.store(read_after_goto);
        REQUIRE(server.ok());
        driver = make_driver(server.port(), clock, 10000);  // longer than the 6 s the handset may hold the reply
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
        // The paused poll never renews the frame, so the slew may spend under kLinkStalenessBound (30 s) of virtual
        // time before the driver calls the link lost. Step only while the slew waits on the clock, not while it is on
        // the socket: the parked poll alone let virtual time grow with the real time a loaded host took.
        const auto idle = parked_threads(clock);
        REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, kTargetDec));
        const auto deadline = Clock::now() + kRealLimit;
        while (!st->e_held.load() && Clock::now() < deadline) {
            step_virtual(clock, 1, idle);
        }
        REQUIRE(st->e_held.load());
    }

    // One full tick on its own thread; it parks on the hold until the hunt ends, the bound runs out or a disconnect.
    void start_probe() {
        const std::size_t parked = clock.waiter_count();  // the paused poll thread waits its period on the clock
        probe = std::thread([this] {
            alpacacore::vendor::synscan::poll_status_now_for_testing(*driver);
            probe_done = true;
        });
        REQUIRE(clock.wait_for_waiters(parked + 1, std::chrono::seconds(2)));  // the probe, parked on the hold
    }

    ~HuntOnTheLine() {
        st->hold_e.store(false);
        if (probe.joinable()) {
            release_until(clock, probe_done);
            probe.join();
        }
        run_virtual(clock, [this] { driver->set_connected(false); });
    }
};

TEST_CASE("SynScan GOTO landing - an AbortSlew overtaking the tick hunt discards its held read",
          "[synscan][telescope][goto-landing]") {
    HuntOnTheLine h;
    std::atomic<bool> overtaken{false};
    alpacacore::vendor::synscan::seams_for_testing(*h.driver).wire_turn_wait.set([&] {
        if (h.st->e_held.load()) overtaken = true;
        h.st->hold_e = false;
    });
    alpacacore::test::abort_slew_stepping(h.clock, *h.driver);
    alpacacore::vendor::synscan::seams_for_testing(*h.driver).wire_turn_wait.set({});
    REQUIRE(overtaken.load());
    CHECK_FALSE(h.driver->get_slewing());
    CHECK(h.st->nudge_starts.load() == 0);
    const auto wire = h.st->wire_log();
    CHECK(std::count(wire.begin(), wire.end(), "M") == 1);
}

TEST_CASE("SynScan GOTO landing - a status tick waits out the hunt and makes no exchange while it holds the line",
          "[synscan][telescope][goto-landing]") {
    HuntOnTheLine h;
    const int reads_e = h.st->position_reads.load();
    const int reads_l = h.st->status_reads.load();
    h.start_probe();  // a probe that sampled instead would queue on the wrapper mutex, not park on the clock
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    CHECK(h.st->position_reads.load() == reads_e);
    CHECK(h.st->status_reads.load() == reads_l);
    CHECK_FALSE(h.probe_done.load());
    // The hunt ends within its 3.4 s budget, inside the probe's 4.9 s bound: the tick then runs.
    h.st->hold_e.store(false);
    const auto deadline = Clock::now() + kRealLimit;
    while (!h.probe_done.load() && Clock::now() < deadline) {
        step_virtual(h.clock);
    }
    CHECK(h.probe_done.load());
    CHECK(h.st->status_reads.load() > reads_l);
}

TEST_CASE("SynScan GOTO landing - a status tick held past its bound does not renew the served frame",
          "[synscan][telescope][goto-landing]") {
    HuntOnTheLine h;
    // The DeviceState TimeStamp is when the poll measured: an old frame served again as new would reset its age.
    const auto frame_age = [&] {
        const auto stamp = alpacacore::test::parse_timestamp(alpacacore::test::time_stamp_of(*h.driver));
        return std::chrono::duration<double>(std::chrono::system_clock::now() - stamp).count();
    };
    const double age_before = frame_age();  // the paused poll has served the connect frame since
    h.start_probe();
    h.clock.advance(std::chrono::seconds(5));  // past the 4.9 s bound, inside the handset's 1 s real timeout
    const auto deadline = Clock::now() + std::chrono::seconds(2);
    while (!h.probe_done.load() && Clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    REQUIRE(h.probe_done.load());
    CHECK(frame_age() > age_before + 4.5);
}

TEST_CASE("SynScan GOTO landing - set_connected(false) ends a tick waiting on the hunt's hold at once",
          "[synscan][telescope][goto-landing]") {
    HuntOnTheLine h;
    // The module's own poll thread takes the tick, so the disconnect has to join it.
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*h.driver, false);
    h.clock.advance(std::chrono::seconds(1));
    std::this_thread::sleep_for(std::chrono::milliseconds(200));  // the woken poll thread parks on the hold
    REQUIRE(h.st->e_held.load());  // the hunt's read is still unanswered, so its hold is still taken
    std::atomic<bool> disconnected{false};
    std::thread closer([&] {
        h.driver->set_connected(false);
        disconnected = true;
    });
    // The clock stays put: the probe's 4.9 s wait is virtual, so only the disconnect can end it. The handset
    // answers the hunt's held read now, so the hunt ends too; the probe's wake-up is the disconnect's own.
    h.st->hold_e.store(false);
    const auto deadline = Clock::now() + std::chrono::seconds(4);
    while (!disconnected.load() && Clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    const bool in_budget = disconnected.load();
    release_until(h.clock, disconnected);
    closer.join();
    CHECK(in_budget);
}

TEST_CASE("SynScan GOTO landing - MoveAxis takes over while the completed GOTO measures its position",
          "[synscan][telescope][goto-landing]") {
    HuntOnTheLine h(1);  // the slew-end position sample, before any landing hunt or correction
    std::atomic<bool> move_claimed{false};
    alpacacore::vendor::synscan::seams_for_testing(*h.driver).wire_turn_wait.set([&] {
        if (h.st->e_held.load()) move_claimed = true;
        h.st->hold_e = false;
    });
    h.driver->move_axis(1, 1.0);
    alpacacore::vendor::synscan::seams_for_testing(*h.driver).wire_turn_wait.set({});
    REQUIRE(move_claimed.load());
    CHECK(h.driver->get_slewing());
    const auto wire = h.st->wire_log();
    CHECK(std::count_if(wire.begin(), wire.end(),
                        [](const auto& command) { return is_dec_rate(command) && !is_dec_rate_stop(command); }) == 1);
    CHECK(h.st->nudge_starts.load() == 1);  // the newly requested Dec motion only
    alpacacore::test::abort_slew_stepping(h.clock, *h.driver);
    CHECK_FALSE(h.driver->get_slewing());
}

// A body superseded while its slew-end sample is on the wire must not publish what it read. A sample whose read failed
// would otherwise mark the position unknown, under the newer GOTO that owns the frame.
TEST_CASE("SynScan GOTO landing - a slew-end sample that fails after a newer GOTO took over leaves the frame alone",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->hold_e.store(true);
    st->hold_e_after_goto.store(1);  // the slew-end position read, held until the test fails it
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, 15000);  // long: only the test ends the held read, not a timeout
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    std::atomic<int> bodies_done{0};
    alpacacore::vendor::synscan::seams_for_testing(*driver).slew_spawn.set([&](std::function<void()> body) {
        return std::thread([&, body = std::move(body)] {
            body();
            ++bodies_done;
        });
    });
    const auto idle = parked_threads(clock);
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa, kTargetDec));
    // Each step waits for the woken body to park again (bounded: once it reads the held position it is on the socket
    // and never parks). Steps that outrun the body would pile up virtual time and age the frame past the 30 s loss
    // bound.
    const auto deadline = Clock::now() + kRealLimit;
    while (!st->e_held.load() && Clock::now() < deadline) {
        if (clock.wait_for_waiter_other_than(idle, std::chrono::milliseconds(5))) {
            clock.advance(kVirtualStep);
            clock.wait_for_woken_settled(std::chrono::milliseconds(100));
        }
    }
    REQUIRE(st->e_held.load());
    REQUIRE_NOTHROW(driver->slew_to_coordinates_async(kTargetRa + 1.0, kTargetDec));
    // The newer GOTO owns the frame; only now does the held read fail, so the failure can never come first.
    st->fail_held_e.store(true);
    st->hold_e.store(false);
    REQUIRE(alpacacore::test::wait_until([&] { return bodies_done.load() >= 1; }, std::chrono::seconds(10)));

    CHECK_NOTHROW(driver->get_right_ascension());
    run_virtual(clock, [&] { driver->set_connected(false); });
}

// The end-of-motion sample keeps a slow field whose read fails (pier side, tracking mode) from the frame it replaces.
TEST_CASE("SynScan GOTO landing - a slew-end sample whose slow reads fail keeps the pier side and tracking",
          "[synscan][telescope][goto-landing]") {
    using SynScanSendFault = alpacacore::test::SendFaultGuard<alpacacore::vendor::synscan::SynScanProtocolWrapper>;
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_counts.store(0);  // lands on the aim: no landing moves, whose own writes would read nothing either
    SynScanSendFault fail_slow_reads(EHOSTUNREACH,
                                     [](const std::string& command) { return command == "p" || command == "t"; });
    alpacacore::test::FakeMountServer server([&, reply = responder(st)](const std::string& command) {
        if (command.starts_with('r')) fail_slow_reads.arm();  // from the GOTO on: the end sample's p and t fail
        return reply(command);
    });
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    const int pier_before = driver->get_side_of_pier();
    REQUIRE(driver->get_tracking());

    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }));

    CHECK(fail_slow_reads.failed() >= 2);
    CHECK(driver->get_side_of_pier() == pier_before);
    CHECK(driver->get_tracking());
    driver->set_connected(false);
}

// The probe waiting on the hunt's hold ends when the Disconnect raises closing_, not when the hunt lets go: here the
// closing hook lifts the wrapper interrupt, so the hunt's held read keeps the line while the Disconnect runs.
TEST_CASE("SynScan GOTO landing - a Disconnect ends a tick waiting on the hold of a hunt that still holds the line",
          "[synscan][telescope][goto-landing]") {
    HuntOnTheLine h;
    std::atomic<bool> probe_ended{false};
    const std::size_t parked = h.clock.waiter_count();
    std::thread probe([&] {
        try {
            alpacacore::vendor::synscan::poll_status_now_for_testing(*h.driver);
        } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): the abandoned tick throws
        }
        probe_ended = true;
    });
    REQUIRE(h.clock.wait_for_waiters(parked + 1, std::chrono::seconds(2)));  // the probe, parked on the hold
    std::atomic<bool> ended_while_hunt_holds{false};
    std::atomic<bool> hook_done{false};
    alpacacore::vendor::synscan::seams_for_testing(*h.driver).closing.set([&] {
        alpacacore::vendor::synscan::SynScanProtocolWrapper::link_holder_for_testing()->set_interrupt(false);
        ended_while_hunt_holds =
            alpacacore::test::wait_until([&] { return probe_ended.load(); }, std::chrono::seconds(3));
        hook_done = true;
    });
    std::atomic<bool> disconnected{false};
    std::thread closer([&] {
        h.driver->set_connected(false);
        disconnected = true;
    });
    REQUIRE(alpacacore::test::wait_until([&] { return hook_done.load(); }, std::chrono::seconds(10)));
    const bool hunt_held_throughout = h.st->e_held.load();
    h.st->hold_e.store(false);
    release_until(h.clock, disconnected);
    closer.join();
    release_until(h.clock, probe_ended);
    probe.join();
    alpacacore::vendor::synscan::seams_for_testing(*h.driver).closing.set({});

    CHECK(hunt_held_throughout);
    CHECK(ended_while_hunt_holds.load());
}

// A blocking GOTO's start hold keeps Slewing true between the moment it is armed and the moment the GOTO reaches the
// handset, whatever a status sample taken in that gap read: the handset has not seen the GOTO yet, so it says idle.
TEST_CASE("SynScan GOTO landing - a status sample taken before the GOTO goes out leaves Slewing true",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_counts.store(0);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    std::atomic<bool> sampled{false};
    std::atomic<int> slewing_in_gap{-1};
    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set([&] {
        if (sampled.exchange(true)) return;
        alpacacore::vendor::synscan::poll_status_now_for_testing(*driver);  // L reads 0: the GOTO is not out yet
        slewing_in_gap = driver->get_slewing() ? 1 : 0;
    });

    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }));

    alpacacore::vendor::synscan::seams_for_testing(*driver).wire_turn_wait.set({});
    CHECK(slewing_in_gap.load() == 1);
    driver->set_connected(false);
}

// A pulse is refused through the whole refinement of a GOTO: the handset reports no GOTO between a landing pass and its
// timed moves, so the driver's own state is the only thing that says the mount is still being brought in.
TEST_CASE("SynScan PulseGuide - a pulse is refused while the landing of a GOTO runs a timed move",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);  // the default 1.96 s of RA offset is finished with a timed RA move
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    const auto idle = parked_threads(clock);
    std::atomic<bool> done{false};
    std::thread slew([&] {
        (void)alpacacore::test::worker_code_of([&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); });
        done = true;
    });
    ScopedJoin guard{slew, [&] { release_until(clock, done); }};
    const auto deadline = Clock::now() + kRealLimit;
    while (st->nudge_starts.load() == 0 && !done.load() && Clock::now() < deadline) {
        step_virtual(clock, 1, idle);
    }
    REQUIRE(st->nudge_starts.load() == 1);  // the RA move is out and the body is waiting it out on the clock

    // On its own thread, stepped while it waits on the clock: a pulse that is accepted parks there.
    int pulse_code = -1;
    run_virtual_on_own_thread(
        clock, [&] { pulse_code = alpacacore::test::error_code_of([&] { driver->pulse_guide(0, 100); }); });
    CHECK(pulse_code == alpacacore::AlpacaError::InvalidOperation);
    CHECK(st->nudge_starts.load() == 1);  // no Dec rate command went out
    release_until(clock, done);
    slew.join();
    run_virtual(clock, [&] { driver->set_connected(false); });
}

// While the landing's RA move has stopped the handset's tracking, a Tracking check from another thread answers from the
// driver's own state: a read of the handset's mode would take the stopped tracking as the mode to restore.
TEST_CASE("SynScan GOTO landing - a slew started during a timed RA move does not read the halted tracking mode",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_move_halts_tracking.store(true);
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
    const auto idle = parked_threads(clock);
    std::atomic<bool> done{false};
    std::thread slew([&] {
        (void)alpacacore::test::worker_code_of([&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); });
        done = true;
    });
    ScopedJoin guard{slew, [&] { release_until(clock, done); }};
    const auto deadline = Clock::now() + kRealLimit;
    while (st->nudge_starts.load() == 0 && !done.load() && Clock::now() < deadline) {
        step_virtual(clock, 1, idle);
    }
    REQUIRE(st->nudge_starts.load() == 1);
    REQUIRE(st->tracking_mode.load() == 0);  // the handset's tracking is halted by the move

    // The new GOTO's Tracking check runs before it takes the mount over.
    CHECK(alpacacore::test::error_code_of([&] { driver->slew_to_coordinates_async(kTargetRa + 1.0, kTargetDec); }) ==
          0);
    release_until(clock, done);
    slew.join();
    run_virtual(clock, [&] { driver->set_connected(false); });
}

// The re-GOTO of a residual beyond a timed move's reach is waited out before the next round reads the position: the
// next read comes once the handset reports the re-GOTO done (3 s, past the 2 s re-GOTO hold), not at once (#3330).
TEST_CASE("SynScan GOTO landing - a landing re-GOTO is waited out before the next round reads (#1030)",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_counts.store(1300);  // 100": beyond 8 s at the default 7.5"/s guide rate
    st->reroll.store(true);
    st->goto_ms.store(3000);
    std::atomic<Clock::rep> regoto_at{0};
    std::atomic<Clock::rep> read_after{0};
    alpacacore::test::FakeMountServer server([&, reply = responder(st)](const std::string& command) {
        if (command.starts_with('r') && st->goto_count.load() == 1) {
            regoto_at = st->now().time_since_epoch().count();
        } else if (command == "e" && regoto_at.load() != 0 && read_after.load() == 0) {
            read_after = st->now().time_since_epoch().count();
        }
        return reply(command);
    });
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    REQUIRE_NOTHROW(run_virtual(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }, 2));

    REQUIRE(st->goto_count.load() == 2);
    REQUIRE(read_after.load() != 0);
    CHECK(Clock::duration(read_after.load() - regoto_at.load()) >= std::chrono::seconds(3));
    driver->set_connected(false);
}

namespace {

// A blocking SlewToCoordinates on its own thread over the fake clock. What that thread sends is kept as one string of
// command letters; `before_send` runs on it ahead of each send, so a case can hold the slew inside an exchange.
struct BlockingLandingRig {
    using SynScanSendFault = alpacacore::test::SendFaultGuard<alpacacore::vendor::synscan::SynScanProtocolWrapper>;

    alpacacore::test::FakeTaskClock clock;
    std::shared_ptr<LandingOffsetHandset> st = std::make_shared<LandingOffsetHandset>();
    alpacacore::test::FakeMountServer server{responder(st)};
    std::unique_ptr<alpacacore::TelescopeDriver> driver;
    std::function<void(const std::string&)> before_send;
    std::atomic<std::thread::id> slewer_id{};
    std::atomic<bool> done{false};
    std::atomic<int> code{-1};  // the Alpaca error code the slew ended with, 0 when it returned
    std::mutex log_mutex;
    std::string log;
    std::thread slewer;
    SynScanSendFault observe{EHOSTUNREACH, [this](const std::string& command) {
                                 if (std::this_thread::get_id() != slewer_id.load()) return false;
                                 {
                                     std::lock_guard<std::mutex> guard(log_mutex);
                                     log += command.empty() ? '?' : command[0];
                                 }
                                 if (before_send) before_send(command);
                                 return false;
                             }};

    BlockingLandingRig() {
        st->attach(clock);
        REQUIRE(server.ok());
        driver = make_driver(server.port(), clock, 10000);
        REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
        alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);
        observe.arm();
    }
    ~BlockingLandingRig() {
        if (slewer.joinable()) {
            release_until(clock, done);
            slewer.join();
        }
        run_virtual(clock, [this] { driver->set_connected(false); });
    }
    BlockingLandingRig(const BlockingLandingRig&) = delete;
    BlockingLandingRig& operator=(const BlockingLandingRig&) = delete;

    std::string sent() {
        std::lock_guard<std::mutex> guard(log_mutex);
        return log;
    }
    void start() {
        slewer = std::thread([this] {
            slewer_id.store(std::this_thread::get_id());
            code.store(alpacacore::test::worker_code_of([&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }));
            done.store(true);
        });
        REQUIRE(alpacacore::test::wait_until([&] { return slewer_id.load() != std::thread::id{}; },
                                             std::chrono::seconds(5)));
    }
    // step_until() on the slew's thread; also ends when the slew returns.
    bool run_until(const std::function<bool()>& pred) {
        (void)alpacacore::test::step_until(clock, [&] { return pred() || done.load(); },
                                           {.step = kVirtualStep,
                                            .limit = std::chrono::minutes(30),
                                            .rendezvous = kRealLimit,
                                            .on_thread = slewer_id.load()});
        return pred();
    }
};

}  // namespace

// A newer slew takes the mount while the landing hunt's first read is on the wire: the old slew ends with that read,
// and neither sends another exchange nor sleeps out the settle time.
TEST_CASE("SynScan GOTO landing - a blocking slew overtaken during its landing hunt sends and sleeps no more",
          "[synscan][telescope][goto-landing]") {
    BlockingLandingRig rig;
    rig.st->ra_offset_counts.store(0);
    rig.st->dec_scripted.store(true);
    rig.st->dec_offset_script[0].store(124);  // the GOTO ends 9.6" off in Dec only: a timed Dec move would follow
    rig.driver->set_slew_settle_time(5);
    alpacacore::test::Latch held;
    std::atomic<int> reads{0};
    rig.before_send = [&](const std::string& command) {
        if (command == "e" && ++reads == 2) held.block();  // the slew-end read, then the hunt's first
    };
    rig.start();
    REQUIRE(rig.run_until([&] { return reads.load() >= 2; }));
    REQUIRE(held.wait_entered());
    const std::string before = rig.sent();
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(kTargetRa + 1.0, kTargetDec));
    held.release();
    // Not stepped: a settle sleep would keep the slew parked on the clock.
    CHECK(alpacacore::test::wait_until([&] { return rig.done.load(); }, std::chrono::seconds(2)));
    CHECK(rig.code.load() == alpacacore::AlpacaError::InvalidOperation);
    CHECK(rig.sent() == before);
}

// The end of the landing publishes where the mount stands, unless a newer slew took it while that read was on the
// wire (a landing that threw publishes too).
TEST_CASE("SynScan GOTO landing - a blocking slew overtaken during its final position read publishes nothing",
          "[synscan][telescope][goto-landing]") {
    const bool far_miss_twice = GENERATE(false, true);
    BlockingLandingRig rig;
    rig.st->ra_offset_counts.store(0);
    if (far_miss_twice) {
        rig.st->ra_scripted.store(true);
        rig.st->ra_offset_script[0].store(kFarMissCounts);
        rig.st->ra_offset_script[1].store(kFarMissCounts);
    }
    alpacacore::test::Latch held;
    std::atomic<int> sample_reads{0};
    std::atomic<char> previous{0};
    // A sample reads `L` and then `e`; the final one is the last such pair of the landing.
    const int final_sample = far_miss_twice ? 3 : 2;
    rig.before_send = [&](const std::string& command) {
        if (command == "e" && previous.load() == 'L' && ++sample_reads == final_sample) held.block();
        previous = command.front();
    };
    rig.start();
    REQUIRE(rig.run_until([&] { return sample_reads.load() >= final_sample; }));
    REQUIRE(held.wait_entered());
    const double ra_before = rig.driver->get_right_ascension();
    rig.st->move_ra(5000);  // where the held read will find the mount
    REQUIRE_NOTHROW(rig.driver->slew_to_coordinates_async(kTargetRa + 1.0, kTargetDec));
    held.release();
    REQUIRE(alpacacore::test::wait_until([&] { return rig.done.load(); }, std::chrono::seconds(5)));
    CHECK(rig.driver->get_right_ascension() == Catch::Approx(ra_before));
}

TEST_CASE("SynScan GOTO landing - a correction drops a poll held across the previous nudge",
          "[synscan][telescope][goto-landing][landing]") {
    namespace sc = alpacacore::vendor::synscan;
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_counts = 0;
    st->dec_offset_script[0] = 150;  // 11.6 arcsec, inside a timed Dec correction's reach
    st->dec_scripted = true;
    st->ignore_nudges = true;  // force a second correction
    alpacacore::test::FakeMountServer server(responder(st));
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    use_fast_guide_rate(*driver);
    sc::set_status_poll_paused_for_testing(*driver, true);

    alpacacore::test::Latch sampled;
    std::thread tick;
    ScopedJoin join{tick, [&] { sampled.release(); }};
    bool held = false;
    std::optional<double> before, after;
    sc::seams_for_testing(*driver).status_poll_after_sample.set([&] { sampled.block(); });
    sc::seams_for_testing(*driver).wire_turn_wait.set([&] {
        if (!st->goto_count.load()) return;
        if (!before) {
            before = driver->get_declination();
            // The first correction has taken its turn. Give just this poll a distinguishable Dec.
            st->dec_raw.fetch_add(100);
            tick = std::thread([&] { sc::poll_status_now_for_testing(*driver); });
            held = sampled.wait_entered();
            st->dec_raw.fetch_sub(100);
        } else if (tick.joinable()) {
            // The second hunt outwaited its bound. Its correction must fence out the earlier poll.
            sampled.release();
            tick.join();
            after = driver->get_declination();
        }
    });
    run_virtual_on_own_thread(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); });
    sc::seams_for_testing(*driver).wire_turn_wait.set(nullptr);
    sc::seams_for_testing(*driver).status_poll_after_sample.set(nullptr);
    REQUIRE(held);
    REQUIRE(st->nudge_starts.load() >= 2);
    REQUIRE(after.has_value());
    CHECK(*after == *before);
    driver->set_connected(false);
}

// The handset leaves the status read unanswered that publishes where a refined landing ended. The GOTO stands, and the
// position of before the landing moves is not served as the place it ended.
// Falsified by: synscan_telescope_driver.cpp publish_measurement_released() dropping `frame.equatorial_known = false`,
// (RightAscension answers with a reading older than the landing).
TEST_CASE("SynScan GOTO landing - a failed read after the refinement leaves the position unknown until the next poll",
          "[synscan][telescope][goto-landing]") {
    alpacacore::test::FakeTaskClock clock;
    auto st = std::make_shared<LandingOffsetHandset>();
    st->attach(clock);
    st->ra_offset_counts.store(0);  // on target: no landing move, so the next `L` is the publishing read's
    std::atomic<bool> landed_frame_read{false};
    std::atomic<int> refused{0};
    alpacacore::test::FakeMountServer server([&, answer = responder(st)](const std::string& command) {
        if (command[0] == 'z' && st->goto_count.load() > 0) landed_frame_read = true;
        if (command[0] == 'L' && landed_frame_read && refused.fetch_add(1) == 0) return std::string{};
        return answer(command);
    });
    REQUIRE(server.ok());
    auto driver = make_driver(server.port(), clock, 300);
    REQUIRE(alpacacore::test::settle_connected(*driver, true, std::chrono::seconds(10)));
    alpacacore::vendor::synscan::set_status_poll_paused_for_testing(*driver, true);

    CHECK_NOTHROW(run_virtual_on_own_thread(clock, [&] { driver->slew_to_coordinates(kTargetRa, kTargetDec); }));

    CHECK(refused == 1);
    CHECK(st->goto_count.load() == 1);
    CHECK(alpacacore::test::error_code_of([&] { (void)driver->get_right_ascension(); }) != 0);
    CHECK(ra_error_arcsec(*driver, kTargetRa) < 3.0);  // polls first
    driver->set_connected(false);
}
