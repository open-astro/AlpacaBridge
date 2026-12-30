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

// Request/response pty fake of a WandererRotator Mini (V1 firmware angle format, V2 on request), or of a Lite V2 with
// Options::model (Options::limited has the formats a unit sent). The rotator
// speaks only when asked, so the streaming fake_serial_streamer.h cannot drive its connect. The
// reply bytes are the ones wandererastro_rotator_protocol_wrapper.cpp parses:
//
//   "1500001"        -> "WandererRotatorMiniA<fw>A<angle*1000>A<backlash>A<reverse>A"
//                       (do_handshake; five 'A'-terminated fields; firmware is the literal
//                       20250101, so a change to the wrapper's firmware floor shows up here;
//                       no '.' in the angle = V1 integer format)
//   "1500002"        -> no reply; the tracked angle goes to zero (set_zero)
//   "1600000"+n*10   -> no reply (set_backlash)
//   "1700001"/"1700000" -> no reply; the motor turns the other way for the same command from then on
//   "Stop"           -> ends a timed move where it stands and reports that angle; no reply when idle
//   <steps+1000000>  -> "<angle*1000>A", the absolute accumulated angle in the V1
//                       integer format (monitor_move). A negative move is six digits,
//                       a positive one seven, so the first digit gives the length:
//                       every config code above is >= 1500000, which no move can reach.
//
// The angle accumulates, signed, as the device's does (wandererastro.instructions.md); it is never
// wrapped. Options::v2 is the V2 format: firmware 20250222, the handshake angle in decimal degrees, and
// a completion report that is the signed distance travelled ("-10.00A").
//
// Options::limited is firmware 20261025 as a Lite V2 answers it: the handshake angle in whole thousandths, the
// completion report as in V2, and "LIMIT" with the motor still for a move that would end outside 0..360.
//
// The fake also keeps the cable's twist, which no real unit reports: the sum of what the motor turned,
// with the direction the reverse flag gives it. The angle count follows the commanded steps whatever the
// flag is; how a real unit counts with the flag on is not known.
//
// By default a move completes at once, so the wrapper's monitor thread ends after its own 600 ms
// quiet window and nothing here sleeps (the concurrency storm). With ms_per_degree > 0 (the
// ConformU host and the tier-2 and tier-3 sweep hosts) the motor turns at that rate: the device is
// silent during the sweep and reports the final angle only when it arrives, and "Stop" ends the move
// at the angle it has reached and reports that at once. A move that arrives while one runs replaces
// it from where it stands, with no report for the replaced one.
//
// KNOWN PARITY GAPS: no acceleration or deceleration (the bench turns about 0.22 s per degree once
// moving; the INDI reference rate of 0.24 s the ConformU host uses is the slower of the two); no firmware
// 20261025 "NP" reply (motor power off is silence, as firmware 20250101 answers).
//
// Every command is recorded ("Stop" and the digit strings) in wire order.

#include <alpacacore/vendor/wandererastro/wandererastro_rotator_protocol_wrapper.h>
#include <poll.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "connect_hold_gate.h"
#include "fake_pty_write.h"

namespace alpacacore::test {

class FakeWandererRotator {
public:
    struct Options {
        bool v2 = false;             // V2 firmware formats (file header)
        bool limited = false;        // firmware 20261025 (file header)
        double start_degrees = 0.0;  // the angle the unit holds when it is switched on
        bool reversed = false;       // the unit's own reverse flag
        vendor::wandererastro::RotatorModel model = vendor::wandererastro::kRotatorMini;  // name and step scale
    };

    /// @p ms_per_degree 0: every move completes at once. Above 0: a move takes |degrees| times this.
    explicit FakeWandererRotator(double ms_per_degree = 0.0) : FakeWandererRotator(ms_per_degree, Options{}) {}

    FakeWandererRotator(double ms_per_degree, Options options)
        : pty_("FakeWandererRotator"),
          ms_per_degree_(ms_per_degree),
          v2_(options.v2),
          limited_(options.limited),
          model_(options.model),
          reversed_(options.reversed),
          angle_milli_(std::lround(options.start_degrees * 1000.0)),
          twist_milli_(options.reversed ? -angle_milli_ : angle_milli_) {
        worker_ = std::thread([this] { run(); });
    }

    ~FakeWandererRotator() {
        stop_.store(true);
        if (worker_.joinable()) worker_.join();
    }

    FakeWandererRotator(const FakeWandererRotator&) = delete;
    FakeWandererRotator& operator=(const FakeWandererRotator&) = delete;

    std::string slave_path() const { return pty_.slave_path(); }

    /// The next handshake reply waits @p delay first (connect_hold_gate.h), so a connect stays in flight.
    void hold_next_reply(std::chrono::milliseconds delay) { hold_ms_.store(static_cast<int>(delay.count())); }

    /// A USB unplug: the driver's side hangs up. Not reversible.
    void sever_link() {
        stop_.store(true);
        if (worker_.joinable()) worker_.join();
        pty_.sever();
    }

    /// DC power off (true) or on: the serial link keeps working, but a move in flight stops where it
    /// stands with no report, and a move sent while the power is off does nothing and reports nothing.
    void set_motor_power_off(bool off) { motor_off_.store(off); }

    std::vector<std::string> commands() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return commands_;
    }

    /// How far the cable is twisted now, in degrees (file header).
    double twist() const { return static_cast<double>(twist_milli_.load()) / 1000.0; }

    /// The move commands so far, as signed degrees.
    std::vector<double> sent_moves() const {
        std::lock_guard<std::mutex> lock(mutex_);
        std::vector<double> moves;
        for (const auto& c : commands_) {
            if (is_move(c)) {
                moves.push_back((std::atof(c.c_str()) - 1000000.0) / model_.steps_per_degree);
            }
        }
        return moves;
    }

    int count(const std::string& cmd) const {
        std::lock_guard<std::mutex> lock(mutex_);
        int n = 0;
        for (const auto& c : commands_) {
            if (c == cmd) ++n;
        }
        return n;
    }

    /// Handshakes that reached the wire: one per connect attempt that got that far.
    int handshakes() const { return count("1500001"); }

    /// Move commands that reached the wire (anything that is not a handshake, a config code or "Stop").
    int moves() const {
        std::lock_guard<std::mutex> lock(mutex_);
        int n = 0;
        for (const auto& c : commands_) {
            if (is_move(c)) ++n;
        }
        return n;
    }

private:
    using Clock = std::chrono::steady_clock;

    static bool is_move(const std::string& cmd) {
        if (cmd == "Stop" || cmd.empty()) return false;
        return std::atoi(cmd.c_str()) < 1500000;
    }

    void run() {
        std::string acc;
        char buf[64];
        while (!stop_.load()) {
            struct pollfd pfd {};
            pfd.fd = pty_.master_fd();
            pfd.events = POLLIN;
            const int ready = poll(&pfd, 1, 20);
            if (moving_ && motor_off_.load()) {
                stop_at(angle_now_milli());  // the motor stopped here; the device says nothing
            }
            if (moving_ && Clock::now() >= move_end_) {
                report_move(stop_at(move_target_milli_));
            }
            if (ready <= 0) continue;
            const ssize_t n = read(pty_.master_fd(), buf, sizeof(buf));
            if (n <= 0) continue;
            acc.append(buf, static_cast<std::size_t>(n));
            drain(acc);
        }
    }

    // Consume every complete command at the front of @p acc; keep a partial tail.
    void drain(std::string& acc) {
        for (;;) {
            while (!acc.empty() && (acc.front() == '\n' || acc.front() == '\r')) acc.erase(0, 1);
            if (acc.empty()) return;
            if (acc.front() == 'S') {
                if (acc.size() < 4) return;
                handle(acc.compare(0, 4, "Stop") == 0 ? "Stop" : "");
                acc.erase(0, 4);
                continue;
            }
            if (acc.front() < '0' || acc.front() > '9') {
                acc.erase(0, 1);  // not a command byte; the firmware ignores it
                continue;
            }
            const std::size_t need = acc.front() == '1' ? 7 : 6;
            if (acc.size() < need) return;
            handle(acc.substr(0, need));
            acc.erase(0, need);
        }
    }

    // Where a timed move stands now, in milli-degrees. Worker thread only.
    long angle_now_milli() const {
        if (!moving_) return angle_milli_;
        const double elapsed_ms = std::chrono::duration<double, std::milli>(Clock::now() - move_start_).count();
        const long travelled = std::lround(elapsed_ms / ms_per_degree_ * 1000.0);
        const long span = move_target_milli_ - angle_milli_;
        if (travelled >= std::labs(span)) return move_target_milli_;
        return angle_milli_ + (span < 0 ? -travelled : travelled);
    }

    void handle(const std::string& cmd) {
        if (cmd.empty()) return;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            commands_.push_back(cmd);
        }
        if (cmd == "Stop") {
            if (moving_) {
                report_move(stop_at(angle_now_milli()));
            }
            return;
        }
        const long value = std::atol(cmd.c_str());
        if (cmd == "1500001") {
            if (const int hold = hold_ms_.exchange(0); hold > 0) {
                alpacacore::test::connect_hold(std::chrono::milliseconds(hold));  // connect_hold_gate.h
            }
            reply(std::string(model_.token) + "A" +
                  (limited_ ? "20261025A"
                   : v2_    ? "20250222A"
                            : "20250101A") +
                  angle_text(angle_now_milli(), v2_) + "A0A" + (reversed_ ? "1A" : "0A"));
        } else if (cmd == "1500002") {
            angle_milli_ = 0;
            moving_ = false;
        } else if (value < 1500000) {
            if (motor_off_.load()) return;
            const double steps = static_cast<double>(value - 1000000);
            const long delta = std::lround(steps * 1000.0 / model_.steps_per_degree);
            if (const long end = angle_now_milli() + delta; limited_ && (end < 0 || end > 360000)) {
                reply("LIMIT\r\n");
                return;
            }
            stop_at(angle_now_milli());  // a move in flight is replaced from where it stands
            if (ms_per_degree_ <= 0.0) {
                report_move(stop_at(angle_milli_ + delta));
                return;
            }
            move_target_milli_ = angle_milli_ + delta;
            move_start_ = Clock::now();
            // milli-degrees times ms per degree is microseconds
            move_end_ = move_start_ +
                        std::chrono::microseconds(std::llround(std::fabs(static_cast<double>(delta)) * ms_per_degree_));
            moving_ = true;
        } else if (cmd == "1700001" || cmd == "1700000") {
            reversed_ = cmd.back() == '1';
        }  // backlash: accepted silently
    }

    // The motor stands at @p angle now: returns how far this move turned, in milli-degrees.
    long stop_at(long angle) {
        const long travelled = angle - angle_milli_;
        angle_milli_ = angle;
        twist_milli_.fetch_add(reversed_ ? -travelled : travelled);
        moving_ = false;
        return travelled;
    }

    static std::string angle_text(long milli, bool decimals) {
        if (!decimals) return std::to_string(milli);
        char text[32];
        std::snprintf(text, sizeof(text), "%.2f", static_cast<double>(milli) / 1000.0);
        return text;
    }

    void report_move(long travelled) {
        const bool relative = v2_ || limited_;
        reply(angle_text(relative ? travelled : angle_milli_, relative) + "A");
    }

    void reply(const std::string& text) { pty_write_bounded(pty_.master_fd(), text, stop_); }

    PtyPair pty_;
    const double ms_per_degree_;
    const bool v2_;
    const bool limited_;
    const vendor::wandererastro::RotatorModel model_;
    std::atomic<bool> stop_{false};
    std::atomic<int> hold_ms_{0};
    std::atomic<bool> motor_off_{false};
    // Worker thread only, twist_milli_ apart.
    bool reversed_;
    long angle_milli_;
    std::atomic<long> twist_milli_;
    bool moving_ = false;
    long move_target_milli_ = 0;
    Clock::time_point move_start_{};
    Clock::time_point move_end_{};

    mutable std::mutex mutex_;
    std::vector<std::string> commands_;

    std::thread worker_;  // last: it starts in the constructor's body, over every member above
};

}  // namespace alpacacore::test
