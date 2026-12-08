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
//   get MODNAME / SN / SWVERS{SWAPP} / MAX_BRIGHTNESS / LIGHT / BRIGHTNESS
//   set {"BRIGHTNESS":n} -> {"res":{"set":{"BRIGHTNESS":"done"}}}, ERROR outside 0..MAX_BRIGHTNESS
//   set {"LIGHT":1|0}    -> {"res":{"set":{"LIGHT":"done"}}}, or no reply with set_light_replies(false)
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
    /// A change the driver did not command (PLAY, the Wi-Fi Virtual HandPad).
    void set_panel(bool light, int level) {
        std::lock_guard<std::mutex> lock(mutex_);
        light_ = light;
        level_ = level;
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
            for (const auto& [key, raw] : overrides_) {
                if (has(req, "\"" + key + "\"")) return value(key, raw);
            }
            if (has(req, "\"MODNAME\"")) return value("MODNAME", quoted(modname_));
            if (has(req, "\"SWVERS\""))
                return value("SWVERS", "{\"SWAPP\":" + quoted(firmware_) + ",\"SWWEB\":\"1.0\"}");
            if (has(req, "\"SN\"")) return value("SN", "\"GIOTTO0042\"");
            if (has(req, "\"MAX_BRIGHTNESS\"")) return value("MAX_BRIGHTNESS", std::to_string(max_));
            if (has(req, "\"LIGHT\"")) return value("LIGHT", light_ ? "1" : "0");
            if (has(req, "\"BRIGHTNESS\"")) return value("BRIGHTNESS", std::to_string(level_));
            return error("unknown key");
        }
        if (verb == "set" && has(req, "\"BRIGHTNESS\"")) {
            const double b = number_after(req, "BRIGHTNESS");
            if (!std::isfinite(b) || b < 0 || b > max_) return error("brightness out of range");
            level_ = static_cast<int>(b);
            return value("BRIGHTNESS", "\"done\"");
        }
        if (verb == "set" && has(req, "\"LIGHT\"")) {
            const double l = number_after(req, "LIGHT");
            if (l != 0.0 && l != 1.0) return error("light out of range");
            light_ = l == 1.0;
            return light_replies_.load() ? value("LIGHT", "\"done\"") : std::string();
        }
        return error("unknown command");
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
    std::vector<std::pair<std::string, std::string>> overrides_;
    std::string modname_ = "GIOTTO";    // as the rig's unit behind the ALTO-1 answers
    std::string firmware_ = "1.03.09";  // the rig's GIOTTO behind the ALTO-1
    int max_ = 255;                     // not yet read from a unit: the rig run replaces it
    bool light_ = false;
    int level_ = 0;
};

}  // namespace alpacacore::test
