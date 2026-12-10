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

// Hardware-free PrimaLuceLab GIOTTO flat field panel behind a pseudo-terminal. The driver opens the pty slave as it
// opens the GIOTTO's USB port; this fake answers the JSON protocol of
// AlpacaCore/external/PrimaLuceLab/GIOTTO-protocol.md, one CRLF-terminated line per request. Every key is unit-wide:
//
//   get MODNAME / SN / SWVERS{SWAPP} / MAX_BRIGHTNESS / LIGHT / BRIGHTNESS / LIGHT_STATUS, several keys in one get
//     answered in one reply (as the rig's GIOTTO answers {"LIGHT":"","BRIGHTNESS":""})
//   set {"BRIGHTNESS":n} -> {"res":{"set":{"BRIGHTNESS":"done"}}}, ERROR outside 0..MAX_BRIGHTNESS
//   set {"LIGHT":1|0}    -> {"res":{"set":{"LIGHT":"done"}}}, or no reply with set_light_replies(false)
// LIGHT_STATUS is "off", "lighting", or "fading" for the next set_fade_reads() reads of it after a LIGHT 1 set or a
// BRIGHTNESS set while lit (the rig's GIOTTO 150 fades for about half a second, one poll); LIGHT 0 is "off" at once.
//   anything else        -> "Error: ..." (the rig's GIOTTO), or {"res":{"<verb>":{"ERROR":"..."}}}

#include <poll.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "connect_hold_gate.h"
#include "fake_pty_write.h"

namespace alpacacore::test {

class FakePrimaLuceGiotto {
public:
    FakePrimaLuceGiotto() : pty_("FakePrimaLuceGiotto") {
        reader_ = std::thread([this] { run(); });
    }

    ~FakePrimaLuceGiotto() {
        stop_.store(true);
        if (reader_.joinable()) reader_.join();
    }

    FakePrimaLuceGiotto(const FakePrimaLuceGiotto&) = delete;
    FakePrimaLuceGiotto& operator=(const FakePrimaLuceGiotto&) = delete;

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

    /// Sets of a whole value of @p key received, e.g. sets("LIGHT", 1).
    int sets(const std::string& key, int value) const {
        return count("\"set\":{\"" + key + "\":" + std::to_string(value) + "}");
    }

    // --- unit ---
    void set_modname(const std::string& m) { set_text(modname_, m); }
    void set_firmware(const std::string& f) { set_text(firmware_, f); }
    void set_max_brightness(int max) {
        std::lock_guard<std::mutex> lock(mutex_);
        max_ = max;
    }
    /// False: a LIGHT set is applied and left unanswered (INDI's GIOTTO reads no reply to it).
    void set_light_replies(bool on) { light_replies_.store(on); }
    /// Reads of LIGHT_STATUS a fade lasts (default 1); -1: the panel reads "fading" until set_panel() or LIGHT 0.
    void set_fade_reads(int reads) {
        std::lock_guard<std::mutex> lock(mutex_);
        fade_reads_ = reads;
    }
    /// One shot: the reply to the next request handled is held (makes Connecting observable).
    void hold_next_reply(std::chrono::milliseconds delay) { hold_ms_.store(static_cast<int>(delay.count())); }
    /// While true every request is recorded and left unanswered, as a hung firmware with the port open.
    void set_silent(bool silent) { silent_.store(silent); }
    /// Requests containing @p needle (as sent, e.g. "\"LIGHT\":1") are refused: a bare "Error: ..." line, as the rig's
    /// GIOTTO writes, or {"ERROR":...} (the ALTO's shape) with set_text_errors(false).
    void refuse(const std::string& needle) {
        std::lock_guard<std::mutex> lock(mutex_);
        refused_.push_back(needle);
    }
    void set_text_errors(bool on) { text_errors_.store(on); }
    /// Requests containing @p needle are recorded and left unanswered (a line that loses them), as refuse() refuses.
    void ignore(const std::string& needle) {
        std::lock_guard<std::mutex> lock(mutex_);
        ignored_.push_back(needle);
    }
    /// Every request is answered again.
    void clear_ignored() {
        std::lock_guard<std::mutex> lock(mutex_);
        ignored_.clear();
    }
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

    // --- panel ---
    bool light() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return light_;
    }
    int brightness() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return level_;
    }
    /// A change the driver did not command (PLAY, the Wi-Fi Virtual HandPad); @p fading starts a fade of
    /// set_fade_reads() reads.
    void set_panel(bool light, int level, bool fading = false) {
        std::lock_guard<std::mutex> lock(mutex_);
        light_ = light;
        level_ = level;
        fade_left_ = light && fading ? fade_reads_ : 0;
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
            for (const auto& needle : ignored_) {
                if (has(req, needle)) return;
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
        }
        if (reply.empty()) return;
        pty_write_bounded(pty_.master_fd(), reply + "\r\n", stop_);
    }

    static bool has(const std::string& s, const std::string& needle) { return s.find(needle) != std::string::npos; }

    static std::string quoted(const std::string& s) { return "\"" + s + "\""; }

    static double number_after(const std::string& req, const std::string& key) {
        const std::size_t at = req.find("\"" + key + "\":");
        if (at == std::string::npos) return std::nan("");
        return std::strtod(req.c_str() + at + key.size() + 3, nullptr);
    }

    static std::string res(const std::string& verb, const std::string& body) {
        return "{\"res\":{" + quoted(verb) + ":" + body + "}}";
    }

    std::string reply_locked(const std::string& req) {
        const std::string verb = has(req, "\"get\"") ? "get" : (has(req, "\"cmd\"") ? "cmd" : "set");
        auto value = [&](const std::string& key, const std::string& json) {
            return res(verb, "{" + quoted(key) + ":" + json + "}");
        };
        auto error = [&](const std::string& why) {
            if (text_errors_.load()) return "Error: " + why;
            return res(verb, "{\"ERROR\":" + quoted(why) + "}");
        };
        for (const auto& needle : refused_) {
            if (has(req, needle)) return error("refused");
        }
        if (verb == "get") {
            // Every key the request names, in one reply; one unknown key refuses the whole request.
            std::string members;
            for (const auto& key : asked_keys(req)) {
                const std::string v = value_locked(key);
                if (v.empty()) return error("unknown key");
                members += (members.empty() ? "" : ",") + quoted(key) + ":" + v;
            }
            if (members.empty()) return error("unknown key");
            return res(verb, "{" + members + "}");
        }
        if (verb == "set" && has(req, "\"BRIGHTNESS\"")) {
            const double b = number_after(req, "BRIGHTNESS");
            if (!std::isfinite(b) || b < 0 || b > max_) return error("brightness out of range");
            level_ = static_cast<int>(b);
            if (light_) fade_left_ = fade_reads_;
            return value("BRIGHTNESS", "\"done\"");
        }
        if (verb == "set" && has(req, "\"LIGHT\"")) {
            const double l = number_after(req, "LIGHT");
            if (l != 0.0 && l != 1.0) return error("light out of range");
            light_ = l == 1.0;
            fade_left_ = light_ ? fade_reads_ : 0;
            return light_replies_.load() ? value("LIGHT", "\"done\"") : std::string();
        }
        return error("unknown command");
    }

    // The keys a get names: the quoted name before each ':""' (the request's empty values).
    static std::vector<std::string> asked_keys(const std::string& req) {
        std::vector<std::string> keys;
        for (std::size_t at = req.find(":\"\""); at != std::string::npos; at = req.find(":\"\"", at + 1)) {
            const std::size_t open = at > 1 ? req.rfind('"', at - 2) : std::string::npos;
            if (open != std::string::npos) keys.push_back(req.substr(open + 1, at - open - 2));
        }
        return keys;
    }

    std::string value_locked(const std::string& key) {
        for (const auto& [k, raw] : overrides_) {
            if (k == key) return raw;
        }
        if (key == "MODNAME") return quoted(modname_);
        if (key == "SWVERS") return "{\"SWAPP\":" + quoted(firmware_) + ",\"SWWEB\":\"1.1\"}";
        if (key == "SN") return "\"GIOTTO15000042\"";  // the rig's form: GIOTTO, the size (150), the serial
        if (key == "MAX_BRIGHTNESS") return std::to_string(max_);
        if (key == "LIGHT") return light_ ? "1" : "0";
        if (key == "BRIGHTNESS") return std::to_string(level_);
        if (key != "LIGHT_STATUS") return {};  // unknown
        if (!light_) return "\"off\"";
        if (fade_left_ == 0) return "\"lighting\"";
        if (fade_left_ > 0) --fade_left_;
        return "\"fading\"";
    }

    PtyPair pty_;
    std::thread reader_;
    std::atomic<bool> stop_{false};
    std::atomic<int> hold_ms_{0};
    std::atomic<bool> silent_{false};
    std::atomic<bool> text_errors_{true};
    std::atomic<bool> hang_up_{false};
    std::atomic<bool> light_replies_{true};

    mutable std::mutex mutex_;
    std::vector<std::string> requests_;
    std::vector<std::string> refused_;
    std::vector<std::string> ignored_;
    std::vector<std::pair<std::string, std::string>> overrides_;
    std::string modname_ = "GIOTTO";    // as the rig's unit behind the ALTO-1 answers
    std::string firmware_ = "1.03.09";  // the rig's GIOTTO behind the ALTO-1
    int max_ = 114;                     // the rig's GIOTTO 150 (2026-12-08)
    bool light_ = false;
    int level_ = 0;
    int fade_reads_ = 1;  // the rig's fade lasts about one 500 ms poll
    int fade_left_ = 0;   // -1: fading until the panel changes
};

}  // namespace alpacacore::test
