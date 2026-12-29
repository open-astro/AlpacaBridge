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

#include <poll.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "connect_hold_gate.h"
#include "fake_pty_write.h"

namespace alpacacore::test {

class FakePrimaLuceAlto {
public:
    FakePrimaLuceAlto() : pty_("FakePrimaLuceAlto") {
        reader_ = std::thread([this] { run(); });
    }

    ~FakePrimaLuceAlto() {
        stop_.store(true);
        if (reader_.joinable()) reader_.join();
    }

    FakePrimaLuceAlto(const FakePrimaLuceAlto&) = delete;
    FakePrimaLuceAlto& operator=(const FakePrimaLuceAlto&) = delete;

    std::string slave_path() const { return pty_.slave_path(); }

    std::vector<std::string> requests() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return requests_;
    }

    void clear_requests() {
        std::lock_guard<std::mutex> lock(mutex_);
        requests_.clear();
    }

    int count(const std::string& needle) const {
        std::lock_guard<std::mutex> lock(mutex_);
        int n = 0;
        for (const auto& r : requests_) {
            if (r.find(needle) != std::string::npos) ++n;
        }
        return n;
    }

    /// Sets of MOT1 POSITION to @p target received.
    int moves_to(int target) const { return count("\"set\":{\"MOT1\":{\"POSITION\":" + std::to_string(target) + "}"); }

    // --- unit ---
    void set_modname(const std::string& m) { set_text(modname_, m); }
    void set_firmware(const std::string& f) { set_text(firmware_, f); }
    /// Answer a get of POSITION and STATUS in one reply (off: only the first key is answered).
    void set_two_key_gets(bool on) { two_key_gets_.store(on); }
    /// One shot: the reply to the next request handled is held (makes Connecting observable).
    void hold_next_reply(std::chrono::milliseconds delay) { hold_ms_.store(static_cast<int>(delay.count())); }
    /// While true every request is recorded and left unanswered, as a hung firmware with the port open.
    void set_silent(bool silent) { silent_.store(silent); }
    /// Requests containing @p needle (as sent, e.g. "\"MOT1\"") are recorded and left unanswered; every other
    /// request is answered, so the handshake completes and only the status poll hangs. The next @p count of them, or
    /// every one.
    void silence(const std::string& needle, int count = std::numeric_limits<int>::max()) {
        std::lock_guard<std::mutex> lock(mutex_);
        silenced_.emplace_back(needle, count);
    }
    /// Requests containing @p needle are carried out and answered with @p line instead of the usual reply.
    void answer_with(const std::string& needle, const std::string& line) {
        std::lock_guard<std::mutex> lock(mutex_);
        answers_.emplace_back(needle, line);
    }
    /// Requests containing @p needle (as sent, e.g. "\"MOT_STOP\"" or "\"POSITION\":100") are refused:
    /// {"ERROR":"<why>"}, or a bare "Error: <why>" line with set_text_errors(true). An ALTO without its 12 V supply
    /// answers every MOT1 get with "12V_PowerSupply_Error" (fork rig, 2026-12-12, #3601).
    void refuse(const std::string& needle, const std::string& why = "refused") {
        std::lock_guard<std::mutex> lock(mutex_);
        refused_.emplace_back(needle, why);
    }
    void set_text_errors(bool on) { text_errors_.store(on); }
    /// A get of @p key answers @p raw_json as the value.
    void override_value(const std::string& key, const std::string& raw_json) {
        std::lock_guard<std::mutex> lock(mutex_);
        overrides_.emplace_back(key, raw_json);
    }
    /// The next request is read and the port hangs up before any reply (a cable pulled mid-exchange).
    void hang_up_on_next_request() { hang_up_.store(true); }
    /// A USB unplug: every driver write fails with EIO from here on. Not reversible.
    void unplug() {
        stop_.store(true);
        if (reader_.joinable()) reader_.join();
        pty_.sever();
    }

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
    bool moving() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return moving_locked();
    }

private:
    void set_text(std::string& field, const std::string& v) {
        std::lock_guard<std::mutex> lock(mutex_);
        field = v;
    }

    void run() {
        std::string pending;
        char buf[256];
        while (!stop_.load()) {
            struct pollfd pfd {};
            pfd.fd = pty_.master_fd();
            pfd.events = POLLIN;
            if (poll(&pfd, 1, 20) <= 0) continue;
            const ssize_t n = read(pty_.master_fd(), buf, sizeof(buf));
            if (n <= 0) continue;
            for (ssize_t i = 0; i < n; ++i) {
                const char c = buf[i];
                if (c == '\r' || c == '\n') {
                    if (!pending.empty()) handle(pending);
                    pending.clear();
                    continue;
                }
                if (pending.empty() && c != '{') continue;
                pending += c;
            }
        }
    }

    void handle(const std::string& req) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            requests_.push_back(req);
        }
        if (silent_.load()) return;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            for (auto& [needle, left] : silenced_) {
                if (left > 0 && has(req, needle)) {
                    --left;
                    return;
                }
            }
        }
        if (hang_up_.exchange(false)) {
            stop_.store(true);  // the reader loop ends; the destructor's join finds it done
            pty_.sever();
            return;
        }
        if (const int hold = hold_ms_.exchange(0); hold > 0) {
            alpacacore::test::connect_hold(std::chrono::milliseconds(hold));  // connect_hold_gate.h
        }
        std::string reply;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            reply = reply_locked(req);
            for (const auto& [needle, line] : answers_) {
                if (has(req, needle)) reply = line;
            }
        }
        pty_write_bounded(pty_.master_fd(), reply + "\r\n", stop_);
    }

    static bool has(const std::string& s, const std::string& needle) { return s.find(needle) != std::string::npos; }

    static std::string quoted(const std::string& s) { return "\"" + s + "\""; }

    static double number_after(const std::string& req, const std::string& key) {
        const std::size_t at = req.find("\"" + key + "\":");
        if (at == std::string::npos) return std::nan("");
        return std::strtod(req.c_str() + at + key.size() + 3, nullptr);
    }

    static std::string res(const std::string& verb, const std::string& node, const std::string& body) {
        const std::string inner = node.empty() ? body : "{" + quoted(node) + ":" + body + "}";
        return "{\"res\":{" + quoted(verb) + ":" + inner + "}}";
    }

    std::string reply_locked(const std::string& req) {
        const std::string verb = has(req, "\"get\"") ? "get" : (has(req, "\"cmd\"") ? "cmd" : "set");
        const std::string node = has(req, "\"MOT1\"") ? "MOT1" : "";
        auto value = [&](const std::string& key, const std::string& json) {
            return res(verb, node, "{" + quoted(key) + ":" + json + "}");
        };
        auto error = [&](const std::string& why) {
            if (text_errors_.load()) return "Error: " + why;
            return res(verb, node, "{\"ERROR\":" + quoted(why) + "}");
        };
        for (const auto& [needle, why] : refused_) {
            if (has(req, needle)) return error(why);
        }
        if (verb == "get") {
            for (const auto& [key, raw] : overrides_) {
                if (has(req, "\"" + key + "\"")) return value(key, raw);
            }
        }
        if (verb == "get" && node.empty()) {
            if (has(req, "\"MODNAME\"")) return value("MODNAME", quoted(modname_));
            if (has(req, "\"SWVERS\""))
                return value("SWVERS", "{\"SWAPP\":" + quoted(firmware_) + ",\"SWWEB\":\"1.0\"}");
            if (has(req, "\"SN\"")) return value("SN", "\"ALTO200042\"");
            return error("unknown key");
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

    PtyPair pty_;
    std::thread reader_;
    std::atomic<bool> stop_{false};
    std::atomic<int> hold_ms_{0};
    std::atomic<bool> silent_{false};
    std::atomic<bool> text_errors_{false};
    std::atomic<bool> hang_up_{false};
    std::atomic<bool> two_key_gets_{true};
    std::atomic<bool> manual_{false};
    std::atomic<int> polls_{2};

    mutable std::mutex mutex_;
    std::vector<std::string> requests_;
    std::vector<std::pair<std::string, std::string>> refused_;  // needle, reason
    std::vector<std::pair<std::string, int>> silenced_;         // needle, requests left to lose
    std::vector<std::pair<std::string, std::string>> answers_;  // needle, reply line
    std::vector<std::pair<std::string, std::string>> overrides_;
    std::string modname_ = "ALTO2";  // as the rig's ALTO-2 answers
    std::string firmware_ = "1.03.11";
    int pos_ = 0;
    int start_ = 0;
    int target_ = 0;
    int polls_left_ = 0;
    bool manual_moving_ = false;
    int short_at_ = -1;
    int move_short_ = -1;
};

}  // namespace alpacacore::test
