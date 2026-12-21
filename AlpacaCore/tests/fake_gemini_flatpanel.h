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

// Hardware-free Gemini flat panel firmware behind a pseudo-terminal. The
// driver opens the pty slave exactly like a USB-serial port; this fake
// answers on the master as one of the three panel firmwares
// (gemini.instructions.md), Pro by default:
// - Pro (Motorized Flat Panel V3), the replies captured from the real panel
//   (firmware 107, 2026-08-25): ">H#" -> "*HGeminiFlatPanelPro#", ">S#" ->
//   "*S0M<light>L<cover>C0D76C405O#", ">O#" -> "*O405#", ">C#" -> "*C70#".
// - Rev2 (Astro Automatic FlatPanel v2, firmware 408): ">H#" ->
//   "*HGeminiFlatPanel#", ">S#" -> "*S19<motor><light><cover>#", ">O#" ->
//   "*OOpened#", ">C#" -> "*CClosed#" (INDI's Rev2 adapter; the driver's exact
//   acks passed ConformU on the real panel).
// - Lite (Astro Flat Panel Cover Lite, firmware 206, light only): ">H#" ->
//   "*HGeminiFlatPanelLite#", ">S#" -> "*S<light>11#" (captured from the
//   vendor app); it has no cover motor, so ">O#" and ">C#" are unknown
//   commands ("*?#") and move nothing.
// Per-command reply delays let a test hold the port the way a slow light
// command or a cover move (10 s on the Pro) does on hardware, which is what
// the driver's fast-path / background-path selection keys on.

#include <poll.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstring>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "connect_hold_gate.h"
#include "fake_pty_write.h"

namespace alpacacore::test {

/// The panel firmware a FakeGeminiFlatPanel answers as (see the header comment).
enum class GeminiPanelFirmware { Lite, Rev2, Pro };

class FakeGeminiFlatPanel {
public:
    explicit FakeGeminiFlatPanel(GeminiPanelFirmware firmware = GeminiPanelFirmware::Pro)
        : firmware_(firmware), pty_("FakeGeminiFlatPanel") {
        // The pty pair is owned by pty_ (fake_pty_write.h), constructed
        // before this body runs; a setup failure throws from there with
        // nothing left open (issue #387).
        reader_ = std::thread([this] { run(); });
    }

    ~FakeGeminiFlatPanel() {
        stop_.store(true);
        if (reader_.joinable()) {
            reader_.join();
        }
    }

    FakeGeminiFlatPanel(const FakeGeminiFlatPanel&) = delete;
    FakeGeminiFlatPanel& operator=(const FakeGeminiFlatPanel&) = delete;

    std::string slave_path() const { return pty_.slave_path(); }
    /// The keep-alive slave fd: shares the driver's termios, so a test can read
    /// back (or retune, as another program would) the line settings (#1202).
    int keepalive_fd() const { return pty_.keepalive_fd(); }

    /// Every command received so far, in wire order (e.g. ">L#", ">B128#").
    std::vector<std::string> commands() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return commands_;
    }

    /// Number of received commands starting with `prefix`.
    int count(const std::string& prefix) const {
        std::lock_guard<std::mutex> lock(mutex_);
        int n = 0;
        for (const auto& c : commands_) {
            if (c.rfind(prefix, 0) == 0) {
                ++n;
            }
        }
        return n;
    }

    /// Index (wire order) of the first received command starting with
    /// `prefix`, or -1.
    int index_of(const std::string& prefix) const {
        std::lock_guard<std::mutex> lock(mutex_);
        for (std::size_t i = 0; i < commands_.size(); ++i) {
            if (commands_[i].rfind(prefix, 0) == 0) {
                return static_cast<int>(i);
            }
        }
        return -1;
    }

    /// Hold the reply to any command starting with `prefix` for `delay`,
    /// simulating a slow firmware command or a mechanical cover move.
    void set_reply_delay(const std::string& prefix, std::chrono::milliseconds delay) {
        std::lock_guard<std::mutex> lock(mutex_);
        delays_.emplace_back(prefix, delay);
    }

    /// Answer any command starting with `prefix` with `reply` instead of its
    /// normal ack (the command's side effect still happens). An empty `reply`
    /// removes the override. A reply longer than the wrapper's 32-character
    /// limit with no terminator makes the driver's transaction throw at once,
    /// without waiting out the serial read timeout.
    void set_reply_override(const std::string& prefix, const std::string& reply) {
        std::lock_guard<std::mutex> lock(mutex_);
        overrides_.erase(prefix);
        if (!reply.empty()) {
            overrides_.emplace(prefix, reply);
        }
    }

    /// Apply any command starting with `prefix` but send no reply (a lost ack); pair with push_unsolicited().
    void set_silent(const std::string& prefix) {
        std::lock_guard<std::mutex> lock(mutex_);
        silent_.push_back(prefix);
    }

    bool light_on() const { return light_on_.load(); }
    int brightness() const { return brightness_.load(); }
    int cover() const { return cover_.load(); }  // 1 = closed, 2 = open (FlatPanelCoverState)

    /// Put `bytes` in the driver's receive queue as an unsolicited reply, the
    /// way a late answer to a timed-out command lands.
    void push_unsolicited(const std::string& bytes) { pty_write_bounded(pty_.master_fd(), bytes, stop_); }

    /// A USB unplug: the reader stops and the pty master closes, so the driver's reads fail with EIO from here on.
    /// Not reversible.
    void unplug() {
        stop_.store(true);
        if (reader_.joinable()) {
            reader_.join();
        }
        pty_.sever();
    }

private:
    void run() {
        std::string pending;
        char buf[64];
        while (!stop_.load()) {
            struct pollfd pfd {};
            pfd.fd = pty_.master_fd();
            pfd.events = POLLIN;
            const int r = poll(&pfd, 1, 20);
            if (r <= 0) {
                continue;
            }
            const ssize_t n = read(pty_.master_fd(), buf, sizeof(buf));
            if (n <= 0) {
                continue;
            }
            for (ssize_t i = 0; i < n; ++i) {
                pending += buf[i];
                if (buf[i] == '#') {
                    handle(pending);
                    pending.clear();
                }
            }
        }
    }

    std::chrono::milliseconds delay_for(const std::string& cmd) const {
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto& [prefix, delay] : delays_) {
            if (cmd.rfind(prefix, 0) == 0) {
                return delay;
            }
        }
        return std::chrono::milliseconds(0);
    }

    void handle(const std::string& cmd) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            commands_.push_back(cmd);
        }
        const bool has_cover = firmware_ != GeminiPanelFirmware::Lite;
        const char light = light_on_.load() ? '1' : '0';
        std::string reply;
        if (cmd == ">H#") {
            reply = firmware_ == GeminiPanelFirmware::Lite   ? "*HGeminiFlatPanelLite#"
                    : firmware_ == GeminiPanelFirmware::Rev2 ? "*HGeminiFlatPanel#"
                                                             : "*HGeminiFlatPanelPro#";
        } else if (cmd == ">V#") {
            reply = firmware_ == GeminiPanelFirmware::Lite   ? "*V206#"
                    : firmware_ == GeminiPanelFirmware::Rev2 ? "*V408#"
                                                             : "*V107#";
        } else if (cmd == ">S#") {
            if (firmware_ == GeminiPanelFirmware::Lite) {
                reply = std::string("*S") + light + "11#";
            } else if (firmware_ == GeminiPanelFirmware::Rev2) {
                reply = std::string("*S190") + light + std::to_string(cover_.load()) + "#";
            } else {
                reply = std::string("*S0M") + light + "L" + std::to_string(cover_.load()) + "C0D76C405O#";
            }
        } else if (cmd == ">J#") {
            reply = "*J" + std::to_string(brightness_.load()) + "#";
        } else if (cmd == ">L#") {
            light_on_.store(true);
            reply = "*L#";
        } else if (cmd == ">D#") {
            light_on_.store(false);
            reply = "*D#";
        } else if (cmd.rfind(">B", 0) == 0) {
            brightness_.store(std::atoi(cmd.c_str() + 2));
            reply = "*B" + std::to_string(brightness_.load()) + "#";
        } else if (cmd == ">O#" && has_cover) {
            reply = firmware_ == GeminiPanelFirmware::Rev2 ? "*OOpened#" : "*O405#";
        } else if (cmd == ">C#" && has_cover) {
            reply = firmware_ == GeminiPanelFirmware::Rev2 ? "*CClosed#" : "*C70#";
        } else {
            reply = "*?#";
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            for (const auto& [prefix, text] : overrides_) {
                if (cmd.rfind(prefix, 0) == 0) {
                    reply = text;
                    break;
                }
            }
        }
        const auto delay = delay_for(cmd);
        if (delay.count() > 0) {
            alpacacore::test::connect_hold(delay);  // connect_hold_gate.h: a ConnectHoldGate holds it until released
        }
        // The cover reaches its end stop when the ack goes out (as on hardware,
        // where the ack arrives only once travel has finished).
        if (cmd == ">O#" && has_cover) {
            cover_.store(2);
        } else if (cmd == ">C#" && has_cover) {
            cover_.store(1);
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            for (const auto& prefix : silent_) {
                if (cmd.rfind(prefix, 0) == 0) {
                    return;
                }
            }
        }
        pty_write_bounded(pty_.master_fd(), reply, stop_);
    }

    const GeminiPanelFirmware firmware_;
    PtyPair pty_;
    std::thread reader_;
    std::atomic<bool> stop_{false};

    mutable std::mutex mutex_;
    std::vector<std::string> commands_;
    std::vector<std::pair<std::string, std::chrono::milliseconds>> delays_;
    std::map<std::string, std::string> overrides_;
    std::vector<std::string> silent_;

    std::atomic<bool> light_on_{false};
    std::atomic<int> brightness_{0};
    std::atomic<int> cover_{1};
};

}  // namespace alpacacore::test
