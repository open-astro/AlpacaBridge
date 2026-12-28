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

// Hardware-free PrimaLuceLab focuser (ESATTO or SESTO SENSO 3) with an ARCO on its rotator port, behind a
// pseudo-terminal. The drivers open the pty slave as they open the focuser's USB port; this fake answers the JSON
// protocol of AlpacaCore/external/PrimaLuceLab/ESATTO-ARCO-protocol.md, one CRLF-terminated line per request:
//
//   get MODNAME / SN / SWVERS{SWAPP} / LEDBLINKSTATUS / ARCO / ARCO_SN / EXT_T     unit-wide values
//   get MOT1 POSITION_STEP (or ABS_POS_STEP) / ABS_POS / STATUS{BUSY,MST} / CAL_MAXPOS / NTC_T  focuser
//   get MOT2 POSITION_DEG / STATUS                                                ARCO, -180..+180
//   cmd MOT1 {"GOTO":n}            -> {"res":{"cmd":{"MOT1":{"GOTO":"done"}}}}, ERROR outside 0..CAL_MAXPOS
//   cmd MOT2 {"MOVE_ABS":{"DEG":d}} -> {"res":{"cmd":{"MOT2":{"DEG":"done"}}}} (the ARCO drops the MOVE_ABS level,
//                                     fork rig 2026-12-12, #3598), ERROR outside -180..+180
//   cmd MOTn {"MOT_STOP":""}        -> done
//   anything else                   -> {"res":{"<verb>":{...{"ERROR":"..."}}}}
//
// Motion advances on reads: the focuser on each POSITION_STEP read, the ARCO on each POSITION_DEG read (the driver's
// first read of a frame), reporting the motor moving and part of the way
// (set_*_polls(), default 2), the last one at the target. Optional knobs reproduce what the drivers must cope
// with: the vendor driver's #GS!/#GR!/#GW! markers, ERR: warning lines before a reply, BUSY 0 while MST is
// still "dec" (INDI, ESATTO firmware 3.05.28), an ARCO that stops short and settles.

#include <poll.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "connect_hold_gate.h"
#include "fake_pty_write.h"

namespace alpacacore::test {

class FakePrimaLuceLab {
public:
    FakePrimaLuceLab() : pty_("FakePrimaLuceLab") {
        reader_ = std::thread([this] { run(); });
    }

    ~FakePrimaLuceLab() {
        stop_.store(true);
        if (reader_.joinable()) reader_.join();
    }

    FakePrimaLuceLab(const FakePrimaLuceLab&) = delete;
    FakePrimaLuceLab& operator=(const FakePrimaLuceLab&) = delete;

    std::string slave_path() const { return pty_.slave_path(); }

    std::vector<std::string> requests() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return requests_;
    }

    int count(const std::string& needle) const {
        std::lock_guard<std::mutex> lock(mutex_);
        int n = 0;
        for (const auto& r : requests_) {
            if (r.find(needle) != std::string::npos) ++n;
        }
        return n;
    }

    /// Sessions opened: each runs the MODNAME handshake once.
    int handshakes() const { return count("\"MODNAME\""); }

    // --- unit ---
    void set_modname(const std::string& m) { set_text(modname_, m); }
    void set_firmware(const std::string& f) { set_text(firmware_, f); }
    /// The SESTO SENSO 3's GET_MODEL_SUBMODEL (empty: the srv request is refused).
    void set_submodel(const std::string& s) { set_text(submodel_, s); }
    /// A unit that refuses GOTO and moves on INDI's MOVE_ABS {"STEP":n} only.
    void set_goto_refused(bool on) { goto_refused_.store(on); }
    /// The ARCO refuses every move (as it does an angle outside -180..+180).
    void set_rotator_move_refused(bool on) { rot_refused_.store(on); }
    /// LEDBLINKSTATUS: "calrestart_..." makes the vendor driver (and this one) refuse Connect.
    void set_led_status(const std::string& s) { set_text(led_status_, s); }
    void set_arco_enabled(bool on) { arco_enabled_.store(on); }
    /// EXT_T as sent: "NC" with no probe.
    void set_external_temperature(const std::string& t) { set_text(ext_t_, t); }
    /// The motor sensor's reading (NTC_T); "NC" or below -120 reads as no sensor.
    void set_motor_temperature(const std::string& t) { set_text(ntc_t_, t); }
    /// Wrap every reply in the vendor driver's markers ("#GR!...#GS!").
    void set_markers(bool on) { markers_.store(on); }
    /// Send one "ERR:" warning line before every reply.
    void set_err_lines(bool on) { err_lines_.store(on); }
    /// The next reply loses its first @p bytes on the wire (an ESATTO 2 reply seen with its head missing).
    void garble_next_reply(int bytes) { garble_.store(bytes); }
    /// One shot: the reply to the next request handled is held (makes Connecting observable).
    void hold_next_reply(std::chrono::milliseconds delay) { hold_ms_.store(static_cast<int>(delay.count())); }
    /// One shot: the reply to the next request naming @p needle is held until @p latch opens.
    void hold_reply_to(const std::string& needle, std::shared_ptr<Latch> latch) {
        std::lock_guard<std::mutex> lock(mutex_);
        latch_needle_ = needle;
        latch_ = std::move(latch);
    }
    /// While true every request is recorded and left unanswered, as a hung firmware with the port open.
    void set_silent(bool silent) { silent_.store(silent); }
    /// The next request goes unanswered (an ESATTO 2 left one status get unanswered during a move).
    void drop_next_reply(int count = 1) { drop_next_.store(count); }
    /// Requests naming @p key are refused: {"ERROR":...}, or a bare "Error: ..." line with set_text_errors(true).
    void refuse_key(const std::string& key, const std::string& why = "") {
        std::lock_guard<std::mutex> lock(mutex_);
        refused_keys_.emplace_back(key, why.empty() ? "refused " + key : why);
    }
    /// Requests naming @p key go unanswered.
    void drop_key(const std::string& key) {
        std::lock_guard<std::mutex> lock(mutex_);
        dropped_keys_.push_back(key);
    }
    void set_text_errors(bool on) { text_errors_.store(on); }
    /// The next reply is preceded by @p line (a late answer to an earlier request, or a line too long to read).
    void prepend_next_reply(const std::string& line) { set_text(prepend_, line); }
    /// A get of @p key answers @p raw_json as the value.
    void override_value(const std::string& key, const std::string& raw_json) {
        std::lock_guard<std::mutex> lock(mutex_);
        overrides_.emplace_back(key, raw_json);
    }
    /// The next command is answered without its "done" (the key's value is "busy").
    void next_command_not_done() { not_done_.store(true); }
    /// The next request is read and the port hangs up before any reply (a cable pulled mid-exchange).
    void hang_up_on_next_request() { hang_up_.store(true); }
    /// A USB unplug: every driver write fails with EIO from here on. Not reversible.
    void unplug() {
        stop_.store(true);
        if (reader_.joinable()) reader_.join();
        pty_.sever();
    }

    // --- focuser (MOT1) ---
    int focuser_position() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return foc_pos_;
    }
    void set_focuser_position(int p) {
        std::lock_guard<std::mutex> lock(mutex_);
        foc_pos_ = foc_target_ = foc_start_ = p;
        foc_polls_left_ = 0;
    }
    void set_max_position(int m) {
        std::lock_guard<std::mutex> lock(mutex_);
        max_pos_ = m;
    }
    void set_focuser_polls(int polls) { foc_polls_.store(polls); }
    /// The ESATTO's two-stage finish: the next move stops @p short_by steps before its target, reports stopped
    /// (BUSY 0, MST stop) for @p pause_polls position reads, then reaches it.
    void set_focuser_pause(int short_by, int pause_polls) {
        std::lock_guard<std::mutex> lock(mutex_);
        foc_short_ = short_by;
        foc_pause_polls_ = pause_polls;
    }
    /// Answer a get of two keys of one node in one reply (off: only the first key is answered).
    void set_two_key_gets(bool on) { two_key_gets_.store(on); }
    /// Status reads after the last moving one that report BUSY 0 with MST still "dec" (the ESATTO's braking).
    void set_braking_polls(int polls) { braking_polls_.store(polls); }
    /// The ESATTO after MOT_STOP (#3599): the next halt coasts @p coast steps on in the move's direction, but the
    /// position keys keep the halt-time position, with the motor stopped, until a get of ABS_POS.
    void set_halt_stale(int coast) {
        std::lock_guard<std::mutex> lock(mutex_);
        halt_coast_ = coast;
    }
    /// Status reads after an accepted command that still report stopped at the old place.
    void set_start_delay_polls(int polls) { start_delay_polls_.store(polls); }
    bool focuser_moving() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return foc_delay_left_ <= 0 && foc_polls_left_ > 0;
    }

    // --- ARCO (MOT2) ---
    /// The ARCO's own angle, -180..+180.
    double rotator_angle() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return rot_pos_;
    }
    void set_rotator_angle(double d) {
        std::lock_guard<std::mutex> lock(mutex_);
        rot_pos_ = rot_target_ = rot_start_ = d;
        rot_polls_left_ = 0;
    }
    void set_rotator_polls(int polls) { rot_polls_.store(polls); }
    /// The next move stops this far short of its target, and reaches it @p settle_polls status reads later.
    void set_rotator_stop_short(double degrees, int settle_polls) {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_short_ = degrees;
        settle_polls_ = settle_polls;
    }
    double last_rotator_command() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return last_rot_cmd_;
    }
    bool rotator_moving() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return rot_delay_left_ <= 0 && rot_polls_left_ > 0;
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
        if (hang_up_.exchange(false)) {
            stop_.store(true);  // the reader loop ends; the destructor's join finds it done
            pty_.sever();
            return;
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            for (const auto& key : dropped_keys_) {
                if (has(req, "\"" + key + "\"")) return;
            }
        }
        if (drop_next_.load() > 0) {
            drop_next_.fetch_sub(1);
            return;
        }
        if (const int hold = hold_ms_.exchange(0); hold > 0) {
            alpacacore::test::connect_hold(std::chrono::milliseconds(hold));  // connect_hold_gate.h
        }
        std::shared_ptr<Latch> latch;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (latch_ && has(req, latch_needle_)) latch.swap(latch_);
        }
        if (latch) latch->block();
        std::string reply;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            reply = reply_locked(req);
        }
        std::string before;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            before.swap(prepend_);
        }
        if (markers_.load()) reply = "#GR!" + reply + "#GS!";
        if (const int cut = garble_.exchange(0); cut > 0) reply.erase(0, std::min<std::size_t>(cut, reply.size() - 1));
        std::string out;
        if (!before.empty()) out += before + "\r\n";
        if (err_lines_.load()) out += "ERR: fake firmware warning\r\n";
        out += reply + "\r\n";
        pty_write_bounded(pty_.master_fd(), out, stop_);
    }

    static bool has(const std::string& s, const std::string& needle) { return s.find(needle) != std::string::npos; }

    static std::string quoted(const std::string& s) { return "\"" + s + "\""; }

    // The number after "<key>": in @p req.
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
        const std::string verb =
            has(req, "\"get\"") ? "get" : (has(req, "\"cmd\"") ? "cmd" : (has(req, "\"srv\"") ? "srv" : "set"));
        const std::string node = has(req, "\"MOT1\"") ? "MOT1" : (has(req, "\"MOT2\"") ? "MOT2" : "");
        auto value = [&](const std::string& key, const std::string& json) {
            return res(verb, node, "{" + quoted(key) + ":" + json + "}");
        };
        auto error = [&](const std::string& why) {
            if (text_errors_.load()) return "Error: " + why;
            return res(verb, node, "{\"ERROR\":" + quoted(why) + "}");
        };
        for (const auto& [key, why] : refused_keys_) {
            if (has(req, "\"" + key + "\"")) return error(why);
        }
        if (verb == "get") {
            for (const auto& [key, raw] : overrides_) {
                if (has(req, "\"" + key + "\"")) return value(key, raw);
            }
        }
        if (verb == "cmd" && not_done_.exchange(false)) {
            const std::size_t open = req.find("{\"", req.find(node.empty() ? "\"cmd\"" : "\"" + node + "\"") + 3);
            const std::size_t close = req.find('"', open + 2);
            return value(req.substr(open + 2, close - open - 2), "\"busy\"");
        }
        char num[64];
        if (verb == "srv" && has(req, "\"GET_MODEL_SUBMODEL\"")) {
            if (submodel_.empty()) return error("unknown service");
            return value("GET_MODEL_SUBMODEL", quoted("Model = SESTOSENSO3, SubModel = " + submodel_ + ", Rev = 1"));
        }
        if (verb == "get" && node.empty()) {
            if (has(req, "\"MODNAME\"")) return value("MODNAME", quoted(modname_));
            if (has(req, "\"SWVERS\""))
                return value("SWVERS", "{\"SWAPP\":" + quoted(firmware_) + ",\"SWWEB\":\"1.0\"}");
            if (has(req, "\"LEDBLINKSTATUS\"")) return value("LEDBLINKSTATUS", quoted(led_status_));
            if (has(req, "\"ARCO_SN\"")) return value("ARCO_SN", "\"ARC00042\"");
            if (has(req, "\"ARCO\"")) return value("ARCO", arco_enabled_.load() ? "1" : "0");
            if (has(req, "\"SN\"")) return value("SN", "\"ESA01234\"");
            if (has(req, "\"EXT_T\"")) return value("EXT_T", quoted(ext_t_));
            return error("unknown key");
        }
        if (verb == "get" && node == "MOT1") {
            if (has(req, "\"POSITION_STEP\"") || has(req, "\"ABS_POS_STEP\"")) {
                const char* key = has(req, "\"POSITION_STEP\"") ? "POSITION_STEP" : "ABS_POS_STEP";
                step_focuser_locked();  // the driver reads the position first: the frame then agrees with STATUS
                if (two_key_gets_.load() && has(req, "\"STATUS\"")) {
                    return res(verb, node,
                               std::string("{\"") + key + "\":" + std::to_string(foc_pos_) +
                                   ",\"STATUS\":" + focuser_status_locked() + "}");
                }
                return value(key, std::to_string(foc_pos_));
            }
            if (has(req, "\"ABS_POS\"")) {
                if (foc_halt_pending_) {  // the get that makes a halted ESATTO report its real stop (#3599)
                    foc_pos_ = foc_target_ = foc_halt_end_;
                    foc_halt_pending_ = false;
                }
                return value("ABS_POS", std::to_string(foc_pos_));
            }
            if (has(req, "\"CAL_MAXPOS\"")) return value("CAL_MAXPOS", std::to_string(max_pos_));
            if (has(req, "\"NTC_T\"")) return value("NTC_T", quoted(ntc_t_));
            if (has(req, "\"STATUS\"")) return value("STATUS", focuser_status_locked());
            return error("unknown key");
        }
        if (verb == "get" && node == "MOT2") {
            if (has(req, "\"POSITION_DEG\"")) {
                step_rotator_locked();  // the driver reads the angle first: the frame then agrees with STATUS
                std::snprintf(num, sizeof(num), "%.4f", rot_pos_);
                return value("POSITION_DEG", num);
            }
            if (has(req, "\"STATUS\"")) {
                const bool moving = rot_delay_left_ <= 0 && rot_polls_left_ > 0;
                return value("STATUS", std::string("{\"BUSY\":") + (moving ? "1" : "0") +
                                           ",\"MST\":" + quoted(moving ? "CstSpeed" : "stop") + "}");
            }
            return error("unknown key");
        }
        if (verb == "cmd" && has(req, "\"MOT_STOP\"")) {
            if (node == "MOT1") {
                if (halt_coast_ != 0) {
                    // Coasts on in the move's direction; the position reads catch up after the stale reads.
                    foc_halt_end_ = foc_pos_ + (foc_target_ >= foc_start_ ? halt_coast_ : -halt_coast_);
                    foc_halt_pending_ = true;
                    halt_coast_ = 0;  // one shot
                }
                foc_target_ = foc_pos_;
                foc_polls_left_ = foc_delay_left_ = 0;
            } else if (node == "MOT2") {
                rot_target_ = rot_pos_;
                rot_polls_left_ = rot_delay_left_ = settle_left_ = 0;
            }
            return value("MOT_STOP", "\"done\"");
        }
        const bool is_goto = has(req, "\"GOTO\"");
        const bool is_move_abs = node == "MOT1" && has(req, "\"MOVE_ABS\"");
        if (verb == "cmd" && node == "MOT1" && is_goto && goto_refused_.load()) return error("unknown command");
        if (verb == "cmd" && node == "MOT1" && is_move_abs && !goto_refused_.load()) return error("unknown command");
        if (verb == "cmd" && node == "MOT1" && (is_goto || is_move_abs)) {
            const double t = number_after(req, is_goto ? "GOTO" : "STEP");
            if (!std::isfinite(t) || t < 0 || t > max_pos_) return error("position out of range");
            if (foc_halt_pending_) {  // a new move starts from the real stop
                foc_pos_ = foc_halt_end_;
                foc_halt_pending_ = false;
            }
            foc_start_ = foc_pos_;
            foc_target_ = static_cast<int>(t);
            foc_polls_left_ = foc_polls_.load();
            foc_delay_left_ = start_delay_polls_.load();
            foc_braking_left_ = braking_polls_.load();
            foc_pause_left_ = foc_short_ != 0 ? foc_pause_polls_ : 0;
            foc_move_short_ = foc_short_;  // this move's shortfall; the knob is one shot
            foc_short_ = 0;
            if (foc_polls_left_ <= 0 && foc_delay_left_ <= 0) foc_pos_ = focuser_end_locked();
            return is_goto ? value("GOTO", "\"done\"") : res(verb, node, "{\"MOVE_ABS\":{\"STEP\":\"done\"}}");
        }
        if (verb == "cmd" && node == "MOT2" && has(req, "\"MOVE_ABS\"")) {
            const double d = number_after(req, "DEG");
            if (!std::isfinite(d) || d < -180.0 || d > 180.0 || rot_refused_.load()) return error("angle out of range");
            last_rot_cmd_ = d;
            rot_start_ = rot_pos_;
            rot_target_ = d;
            rot_short_target_ = d - (d >= rot_pos_ ? stop_short_ : -stop_short_);
            settle_left_ = stop_short_ != 0.0 ? settle_polls_ : 0;
            stop_short_ = 0.0;
            rot_polls_left_ = rot_polls_.load();
            rot_delay_left_ = start_delay_polls_.load();
            if (rot_polls_left_ <= 0 && rot_delay_left_ <= 0) rot_pos_ = settle_left_ > 0 ? rot_short_target_ : d;
            return res(verb, node, "{\"DEG\":\"done\"}");  // the ARCO's own shape: no MOVE_ABS level (#3598)
        }
        return error("unknown command");
    }

    std::string focuser_status_locked() {
        const bool moving = foc_delay_left_ <= 0 && foc_polls_left_ > 0;
        const bool braking = !moving && foc_braking_left_ > 0;
        if (braking) --foc_braking_left_;
        const char* mst = moving ? "CstSpeed" : (braking ? "dec" : "stop");
        return std::string("{\"BUSY\":") + (moving ? "1" : "0") + ",\"MST\":" + quoted(mst) + "}";
    }

    int focuser_end_locked() const { return foc_pause_left_ > 0 ? foc_target_ - foc_move_short_ : foc_target_; }

    void step_focuser_locked() {
        if (foc_halt_pending_) return;  // halted: stale until a get of ABS_POS
        if (foc_delay_left_ > 0) {
            if (--foc_delay_left_ > 0 || foc_polls_left_ > 0) return;
            foc_pos_ = focuser_end_locked();
            return;
        }
        if (foc_polls_left_ <= 0) {
            // Paused short of the target: the final approach starts once the pause is over.
            if (foc_pause_left_ > 0 && --foc_pause_left_ == 0) foc_pos_ = foc_target_;
            return;
        }
        --foc_polls_left_;
        const int total = foc_polls_.load();
        const int end = focuser_end_locked();
        if (foc_polls_left_ == 0 || total <= 0) {
            foc_pos_ = end;
            foc_polls_left_ = 0;
        } else {
            foc_pos_ = foc_start_ + (end - foc_start_) * (total - foc_polls_left_) / total;
        }
    }

    void step_rotator_locked() {
        if (rot_delay_left_ > 0) {
            if (--rot_delay_left_ > 0 || rot_polls_left_ > 0) return;
            rot_pos_ = settle_left_ > 0 ? rot_short_target_ : rot_target_;
            return;
        }
        if (rot_polls_left_ > 0) {
            --rot_polls_left_;
            const int total = rot_polls_.load();
            const double end = settle_left_ > 0 ? rot_short_target_ : rot_target_;
            if (rot_polls_left_ == 0 || total <= 0) {
                rot_pos_ = end;
                rot_polls_left_ = 0;
            } else {
                rot_pos_ = rot_start_ + (end - rot_start_) * (total - rot_polls_left_) / total;
            }
            return;
        }
        // Stopped short: the angle creeps onto the target once the settle polls are over.
        if (settle_left_ > 0 && --settle_left_ == 0) rot_pos_ = rot_target_;
    }

    PtyPair pty_;
    std::thread reader_;
    std::atomic<bool> stop_{false};
    std::atomic<int> hold_ms_{0};
    std::atomic<bool> silent_{false};
    std::atomic<int> drop_next_{0};
    std::atomic<bool> text_errors_{false};
    std::atomic<bool> not_done_{false};
    std::atomic<bool> hang_up_{false};
    std::vector<std::pair<std::string, std::string>> refused_keys_;
    std::vector<std::string> dropped_keys_;
    std::vector<std::pair<std::string, std::string>> overrides_;
    std::string prepend_;
    std::atomic<bool> markers_{false};
    std::atomic<int> garble_{0};
    std::atomic<bool> err_lines_{false};
    std::atomic<bool> arco_enabled_{true};
    std::atomic<bool> goto_refused_{false};
    std::atomic<bool> rot_refused_{false};
    std::atomic<int> foc_polls_{2};
    std::atomic<int> rot_polls_{2};
    std::atomic<int> braking_polls_{0};
    std::atomic<bool> two_key_gets_{false};
    std::atomic<int> start_delay_polls_{0};

    mutable std::mutex mutex_;
    std::vector<std::string> requests_;
    std::string latch_needle_;  // hold_reply_to()
    std::shared_ptr<Latch> latch_;
    std::string modname_ = "ESATTO2";
    std::string firmware_ = "3.05.28";
    std::string led_status_ = "normal";
    std::string ext_t_ = "NC";
    std::string ntc_t_ = "18.25";
    std::string submodel_;
    int foc_pos_ = 1000;
    int foc_start_ = 1000;
    int foc_target_ = 1000;
    int foc_polls_left_ = 0;
    int foc_delay_left_ = 0;
    int foc_braking_left_ = 0;
    int foc_short_ = 0;
    int foc_move_short_ = 0;
    int foc_pause_polls_ = 0;
    int foc_pause_left_ = 0;
    int halt_coast_ = 0;
    int foc_halt_end_ = 0;
    bool foc_halt_pending_ = false;
    int max_pos_ = 60000;
    double rot_pos_ = 10.0;
    double rot_start_ = 10.0;
    double rot_target_ = 10.0;
    double rot_short_target_ = 10.0;
    double last_rot_cmd_ = std::nan("");
    int rot_polls_left_ = 0;
    int rot_delay_left_ = 0;
    double stop_short_ = 0.0;
    int settle_polls_ = 0;
    int settle_left_ = 0;
};

}  // namespace alpacacore::test
