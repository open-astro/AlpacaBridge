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

// A pty-backed Pegasus Astro Falcon Rotator v2: one command line in, one reply line out, per the vendor's command list
// (AlpacaCore/external/PegasusAstro/FalconRotator2-protocol.md). MD starts a turn at speed() degrees per second that FA
// reports running. With the cable limit on, the angle travels from -140 to 220 degrees, so some turns go the long way.

#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "connect_hold_gate.h"
#include "fake_pty_write.h"

namespace alpacacore::test {

class FakePegasusFalcon {
public:
    FakePegasusFalcon() : pty_("FakePegasusFalcon") {
        reader_ = std::thread([this] { run(); });
    }
    ~FakePegasusFalcon() {
        stop_.store(true);
        if (reader_.joinable()) reader_.join();
    }
    FakePegasusFalcon(const FakePegasusFalcon&) = delete;
    FakePegasusFalcon& operator=(const FakePegasusFalcon&) = delete;

    std::string slave_path() const { return pty_.slave_path(); }

    std::vector<std::string> commands() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return commands_;
    }
    /// How many commands start with @p prefix.
    int count(const std::string& prefix) const {
        std::lock_guard<std::mutex> lock(mutex_);
        return static_cast<int>(std::count_if(commands_.begin(), commands_.end(),
                                              [&](const std::string& c) { return c.starts_with(prefix); }));
    }
    /// The last MD line, empty when none was sent.
    std::string last_move() const {
        std::lock_guard<std::mutex> lock(mutex_);
        for (auto it = commands_.rbegin(); it != commands_.rend(); ++it) {
            if (it->starts_with("MD:")) return *it;
        }
        return {};
    }

    void set_speed(double degrees_per_second) {
        std::lock_guard<std::mutex> lock(mutex_);
        speed_ = degrees_per_second;
    }
    /// Manual moves: a turn runs until finish_move(), whatever the time (deterministic tests).
    void set_manual_moves(bool manual) {
        std::lock_guard<std::mutex> lock(mutex_);
        manual_ = manual;
    }
    /// End the running turn now at its target, or @p short_by degrees before it.
    void finish_move(double short_by = 0.0) {
        std::lock_guard<std::mutex> lock(mutex_);
        position_ = target_ - short_by;
        moving_ = false;
    }
    /// MD is answered but the motor never turns.
    void set_stalled(bool stalled) {
        std::lock_guard<std::mutex> lock(mutex_);
        stalled_ = stalled;
    }
    /// The unit's own angle, 0..360.
    void set_position(double degrees) {
        std::lock_guard<std::mutex> lock(mutex_);
        position_ = target_ = travel_angle(degrees);
    }
    double position() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return wrapped(position_);
    }
    bool moving() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return moving_;
    }
    /// The unit's stored direction flag (FN), as FA reports it.
    void set_reversed(bool reversed) {
        std::lock_guard<std::mutex> lock(mutex_);
        reversed_ = reversed;
    }
    void set_cable_limit(bool on) {
        std::lock_guard<std::mutex> lock(mutex_);
        cable_limit_ = on;
    }
    /// A hung unit: commands are read but nothing is answered or done.
    void set_muted(bool muted) { muted_.store(muted); }
    /// The next reply goes out this much later.
    void hold_next_reply(std::chrono::milliseconds hold) { hold_ms_.store(static_cast<int>(hold.count())); }
    /// Every command starting with @p prefix is answered with @p reply instead (sent as it is, no newline added;
    /// empty: no answer). The command still takes effect.
    void set_raw_reply(const std::string& prefix, const std::string& reply) {
        std::lock_guard<std::mutex> lock(mutex_);
        raw_replies_[prefix] = reply;
    }
    void clear_raw_replies() {
        std::lock_guard<std::mutex> lock(mutex_);
        raw_replies_.clear();
    }
    /// A USB unplug: the pty master closes, so the driver's reads and writes fail. Not reversible.
    void unplug() {
        stop_.store(true);
        if (reader_.joinable()) reader_.join();
        pty_.sever();
    }

private:
    static double wrapped(double degrees) {
        const double w = std::fmod(degrees, 360.0);
        return w < 0 ? w + 360.0 : w;
    }
    // Caller holds mutex_. Where an angle lies on the travel: with the cable limit on, past 220 it is reached
    // backwards.
    double travel_angle(double degrees) const {
        const double w = wrapped(degrees);
        return cable_limit_ && w > 220.0 ? w - 360.0 : w;
    }

    void run() {
        std::string pending;
        char buf[64];
        auto last = std::chrono::steady_clock::now();
        while (!stop_.load()) {
            const auto now = std::chrono::steady_clock::now();
            turn(std::chrono::duration<double>(now - last).count());
            last = now;
            struct pollfd pfd {};
            pfd.fd = pty_.master_fd();
            pfd.events = POLLIN;
            if (poll(&pfd, 1, 10) <= 0) continue;
            const ssize_t n = read(pty_.master_fd(), buf, sizeof(buf));
            for (ssize_t i = 0; i < n; ++i) {
                if (buf[i] != '\n') {
                    pending += buf[i];
                    continue;
                }
                handle(pending);
                pending.clear();
            }
        }
    }

    void turn(double seconds) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!moving_ || manual_) return;
        const double left = target_ - position_;
        const double step = speed_ * seconds;
        if (std::abs(left) <= step) {
            position_ = target_;
            moving_ = false;
        } else {
            position_ += left > 0 ? step : -step;
        }
    }

    void handle(const std::string& cmd) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            commands_.push_back(cmd);
        }
        if (muted_.load()) return;
        if (const int ms = hold_ms_.exchange(0); ms > 0) connect_hold(std::chrono::milliseconds(ms));
        std::string reply;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            reply = answer_locked(cmd) + "\n";
            for (const auto& [prefix, raw] : raw_replies_) {
                if (cmd.starts_with(prefix)) reply = raw;
            }
        }
        pty_write_bounded(pty_.master_fd(), reply, stop_);
    }

    std::string answer_locked(const std::string& cmd) {
        if (cmd == "F#") return "F2R_00001234_A";
        if (cmd == "FV") return "FV:1.3";
        if (cmd == "FLIM") return cable_limit_ ? "FLIM:1" : "FLIM:0";
        if (cmd == "FA") {
            char text[64];
            std::snprintf(text, sizeof(text), "F2R:%.2f:%d:5:16:%d", wrapped(position_), moving_ ? 1 : 0,
                          reversed_ ? 1 : 0);
            return text;
        }
        if (cmd.starts_with("MD:")) {
            target_ = travel_angle(std::atof(cmd.c_str() + 3));
            moving_ = !stalled_;
            return cmd;
        }
        if (cmd == "FH") {
            moving_ = false;
            target_ = position_;
            return "FH:1";
        }
        return "ERR";
    }

    PtyPair pty_;
    std::thread reader_;
    std::atomic<bool> stop_{false};
    std::atomic<bool> muted_{false};
    std::atomic<int> hold_ms_{0};

    mutable std::mutex mutex_;
    std::vector<std::string> commands_;
    std::map<std::string, std::string> raw_replies_;
    double position_ = 0.0;  // on the travel, so it may be negative
    double target_ = 0.0;
    double speed_ = 1000.0;
    bool moving_ = false;
    bool manual_ = false;
    bool stalled_ = false;
    bool reversed_ = false;
    bool cable_limit_ = true;
};

}  // namespace alpacacore::test
