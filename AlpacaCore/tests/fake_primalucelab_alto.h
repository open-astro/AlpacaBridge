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

// Hardware-free PrimaLuceLab ALTO cover motor behind a pseudo-terminal. The driver opens the pty slave as it opens the
// ALTO's USB port; this fake answers the JSON protocol of AlpacaCore/external/PrimaLuceLab/ALTO-protocol.md, one
// CRLF-terminated line per request:
//
//   get MODNAME / SN / SWVERS{SWAPP}                 unit-wide values
//   get MOT1 POSITION / STATUS{BUSY,MST}             0 closed .. 100 open; both keys in one get by default
//   set MOT1 {"POSITION":n}  -> {"res":{"set":{"MOT1":{"POSITION":"done"}}}}, ERROR outside 0..100
//   cmd MOT1 {"MOT_STOP":""} -> done
//   anything else            -> {"res":{"<verb>":{...{"ERROR":"..."}}}}
//
// Motion advances on POSITION reads (the driver's first key of a frame): set_polls() reads (default 2) report the
// motor moving and part of the way, the last one at the target. With set_manual_moves(true) a move runs until
// finish_move(). set_stop_short() makes the next move stop part-way and report stopped.

#include <atomic>
#include <cmath>
#include <mutex>
#include <string>

#include "fake_primalucelab_unit.h"

namespace alpacacore::test {

class FakePrimaLuceAlto : public FakePrimaLuceUnit {
public:
    // As the rig's ALTO-2 answers.
    FakePrimaLuceAlto() : FakePrimaLuceUnit("FakePrimaLuceAlto", "ALTO2", "ALTO200042", "1.03.11", false) {
        start_reader();
    }
    ~FakePrimaLuceAlto() override { stop_reader(); }

    /// Sets of MOT1 POSITION to @p target received.
    int moves_to(int target) const { return count("\"set\":{\"MOT1\":{\"POSITION\":" + std::to_string(target) + "}"); }

    // --- unit ---
    /// Answer a get of POSITION and STATUS in one reply (off: only the first key is answered).
    void set_two_key_gets(bool on) { two_key_gets_.store(on); }

    // --- cover motor (MOT1) ---
    int position() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return pos_;
    }
    void set_position(int p) {
        std::lock_guard<std::mutex> lock(mutex_);
        pos_ = start_ = target_ = p;
        polls_left_ = 0;
        manual_moving_ = false;
    }
    void set_polls(int polls) { polls_.store(polls); }
    /// Moves run (BUSY 1, half-way) until finish_move().
    void set_manual_moves(bool on) { manual_.store(on); }
    /// Ends a manual move: at the target, or where set_stop_short() put it.
    void finish_move() {
        std::lock_guard<std::mutex> lock(mutex_);
        manual_moving_ = false;
        pos_ = end_locked();
    }
    /// The next move stops at @p position instead of its target, and reports stopped there.
    void set_stop_short(int position) {
        std::lock_guard<std::mutex> lock(mutex_);
        short_at_ = position;
    }
    /// A move the driver did not command (PrimaLuceLab's software, or the hand controller): runs until finish_move().
    void start_external_move(int target) {
        std::lock_guard<std::mutex> lock(mutex_);
        start_ = pos_;
        target_ = target;
        move_short_ = -1;
        manual_moving_ = true;
        pos_ = (start_ + target_) / 2;
    }
    /// MOT_STOP answers done while the motor still runs down: moving until finish_move().
    void set_coast_on_stop(bool on) { coast_.store(on); }
    bool moving() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return moving_locked();
    }

private:
    std::string reply_locked(const std::string& req) override {
        const std::string verb = verb_of(req);
        const std::string node = has(req, "\"MOT1\"") ? "MOT1" : "";
        auto value = [&](const std::string& key, const std::string& json) {
            return res(verb, node, "{" + quoted(key) + ":" + json + "}");
        };
        auto error = [&](const std::string& why) { return error_locked(verb, node, why); };
        if (const auto* why = refusal_locked(req)) return error(*why);
        if (verb == "get") {
            for (const auto& key : asked_keys(req)) {
                if (const std::string v = identity_locked(key); !v.empty()) return value(key, v);
            }
        }
        if (verb == "get" && node == "MOT1") {
            if (has(req, "\"POSITION\"")) {
                step_locked();  // the driver reads the position first: the frame then agrees with STATUS
                if (two_key_gets_.load() && has(req, "\"STATUS\"")) {
                    return res(verb, node,
                               "{\"POSITION\":" + std::to_string(pos_) + ",\"STATUS\":" + status_locked() + "}");
                }
                return value("POSITION", std::to_string(pos_));
            }
            if (has(req, "\"STATUS\"")) return value("STATUS", status_locked());
            return error("unknown key");
        }
        if (verb == "cmd" && node == "MOT1" && has(req, "\"MOT_STOP\"")) {
            if (coast_.load()) return value("MOT_STOP", "\"done\"");
            target_ = pos_;
            polls_left_ = 0;
            manual_moving_ = false;
            short_at_ = -1;
            return value("MOT_STOP", "\"done\"");
        }
        if (verb == "set" && node == "MOT1" && has(req, "\"POSITION\"")) {
            const double t = number_after(req, "POSITION");
            if (!std::isfinite(t) || t < 0 || t > 100) return error("position out of range");
            start_ = pos_;
            target_ = static_cast<int>(t);
            move_short_ = short_at_;  // this move's stop; the knob is one shot
            short_at_ = -1;
            if (manual_.load()) {
                manual_moving_ = true;
                pos_ = (start_ + end_locked()) / 2;
            } else {
                polls_left_ = polls_.load();
                if (polls_left_ <= 0) pos_ = end_locked();
            }
            return value("POSITION", "\"done\"");
        }
        return error("unknown command");
    }

    int end_locked() const { return move_short_ >= 0 ? move_short_ : target_; }

    bool moving_locked() const { return manual_moving_ || polls_left_ > 0; }

    std::string status_locked() const {
        const bool m = moving_locked();
        return std::string("{\"BUSY\":") + (m ? "1" : "0") + ",\"MST\":" + quoted(m ? "CstSpeed" : "stop") + "}";
    }

    void step_locked() {
        if (polls_left_ <= 0) return;
        --polls_left_;
        const int total = polls_.load();
        const int end = end_locked();
        if (polls_left_ == 0 || total <= 0) {
            pos_ = end;
            polls_left_ = 0;
        } else {
            pos_ = start_ + (end - start_) * (total - polls_left_) / total;
        }
    }

    std::atomic<bool> two_key_gets_{true};
    std::atomic<bool> manual_{false};
    std::atomic<bool> coast_{false};
    std::atomic<int> polls_{2};

    int pos_ = 0;
    int start_ = 0;
    int target_ = 0;
    int polls_left_ = 0;
    bool manual_moving_ = false;
    int short_at_ = -1;
    int move_short_ = -1;
};

}  // namespace alpacacore::test
