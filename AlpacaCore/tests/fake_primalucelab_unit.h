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

// What the ALTO and GIOTTO fakes share: the pseudo-terminal the driver opens as the unit's USB port, the reader that
// takes one JSON request a line, the fault knobs, and the identity keys both units answer. Each fake answers its own
// requests in reply_locked().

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

class FakePrimaLuceUnit {
public:
    FakePrimaLuceUnit(const FakePrimaLuceUnit&) = delete;
    FakePrimaLuceUnit& operator=(const FakePrimaLuceUnit&) = delete;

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

    void set_modname(const std::string& m) { set_text(modname_, m); }
    void set_firmware(const std::string& f) { set_text(firmware_, f); }
    /// One shot: the reply to the next request handled is held (makes Connecting observable).
    void hold_next_reply(std::chrono::milliseconds delay) { hold_ms_.store(static_cast<int>(delay.count())); }
    /// While true every request is recorded and left unanswered, as a hung firmware with the port open.
    void set_silent(bool silent) { silent_.store(silent); }
    /// Requests containing @p needle (as sent, e.g. "\"MOT_STOP\"" or "\"LIGHT\":1") are refused: a bare
    /// "Error: <why>" line, or {"ERROR":"<why>"} under the request's node, as set_text_errors() picks. An ALTO without
    /// its 12 V supply answers every MOT1 get with "12V_PowerSupply_Error" (fork rig, 2026-12-12, #3601).
    void refuse(const std::string& needle, const std::string& why = "refused") {
        std::lock_guard<std::mutex> lock(mutex_);
        refused_.emplace_back(needle, why);
    }
    void set_text_errors(bool on) { text_errors_.store(on); }
    /// Requests containing @p needle are recorded and left unanswered (a line that loses them), as refuse() refuses:
    /// the next @p count of them, or every one.
    void ignore(const std::string& needle, int count = std::numeric_limits<int>::max()) {
        std::lock_guard<std::mutex> lock(mutex_);
        ignored_.emplace_back(needle, count);
    }
    /// Requests containing @p needle are carried out and answered with @p line instead of the usual reply.
    void answer_with(const std::string& needle, const std::string& line) {
        std::lock_guard<std::mutex> lock(mutex_);
        answers_.emplace_back(needle, line);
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
        stop_reader();
        pty_.sever();
    }

protected:
    FakePrimaLuceUnit(const char* name, std::string modname, std::string serial, std::string firmware, bool text_errors)
        : modname_(std::move(modname)),
          firmware_(std::move(firmware)),
          pty_(name),
          text_errors_(text_errors),
          serial_(std::move(serial)) {}
    // The fake itself stops the reader first (stop_reader()): its reply_locked() and its state go before this.
    virtual ~FakePrimaLuceUnit() = default;

    /// Called last in the fake's constructor, when reply_locked() can run.
    void start_reader() {
        reader_ = std::thread([this] { run(); });
    }
    void stop_reader() {
        stop_.store(true);
        if (reader_.joinable()) reader_.join();
    }

    /// The reply line to @p req, empty for none. Called on the reader thread under mutex_.
    virtual std::string reply_locked(const std::string& req) = 0;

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

    std::string error_locked(const std::string& verb, const std::string& node, const std::string& why) const {
        if (text_errors_.load()) return "Error: " + why;
        return res(verb, node, "{\"ERROR\":" + quoted(why) + "}");
    }

    static std::string verb_of(const std::string& req) {
        return has(req, "\"get\"") ? "get" : (has(req, "\"cmd\"") ? "cmd" : "set");
    }

    /// Why refuse() refuses @p req; nullptr when it does not.
    const std::string* refusal_locked(const std::string& req) const {
        for (const auto& [needle, why] : refused_) {
            if (has(req, needle)) return &why;
        }
        return nullptr;
    }

    /// The JSON value of a unit-wide key both units answer, or an override_value(); empty for any other key.
    std::string identity_locked(const std::string& key) const {
        for (const auto& [k, raw] : overrides_) {
            if (k == key) return raw;
        }
        if (key == "MODNAME") return quoted(modname_);
        if (key == "SWVERS") return "{\"SWAPP\":" + quoted(firmware_) + ",\"SWWEB\":\"1.1\"}";
        if (key == "SN") return quoted(serial_);
        return {};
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

    mutable std::mutex mutex_;  // guards the state below and the fake's own
    std::string modname_;
    std::string firmware_;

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
            for (auto& [needle, left] : ignored_) {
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
        if (reply.empty()) return;
        pty_write_bounded(pty_.master_fd(), reply + "\r\n", stop_);
    }

    PtyPair pty_;
    std::thread reader_;
    std::atomic<bool> stop_{false};
    std::atomic<int> hold_ms_{0};
    std::atomic<bool> silent_{false};
    std::atomic<bool> text_errors_;
    std::atomic<bool> hang_up_{false};
    std::string serial_;
    std::vector<std::string> requests_;
    std::vector<std::pair<std::string, std::string>> refused_;  // needle, reason
    std::vector<std::pair<std::string, int>> ignored_;          // needle, requests left to lose
    std::vector<std::pair<std::string, std::string>> answers_;  // needle, reply line
    std::vector<std::pair<std::string, std::string>> overrides_;
};

}  // namespace alpacacore::test
