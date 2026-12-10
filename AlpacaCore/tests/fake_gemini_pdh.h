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

// Pty-backed fake Gemini Power & Data Hubs Advanced 3 for hardware-free
// wire-level tests. Speaks the protocol summarized in
// AlpacaCore/external/Gemini/PowerDataHubAdv3-protocol.md (as decompiled from
// the vendor's ASCOM driver): >H#/>V#/>G# queries get replies, set commands
// (>O/>C/>X/>Y/>Z/>M) update the fake's state and are deliberately NOT
// acknowledged, so the driver can never come to depend on an ack the real
// firmware might not send. Optionally streams *G status frames unprompted to
// exercise the reader thread's routing (streamed frame vs. pending request).

#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "connect_hold_gate.h"
#include "fake_pty_write.h"

namespace alpacacore::test {

class FakeGeminiPdh {
public:
    FakeGeminiPdh() : pty_("FakeGeminiPdh") {
        // The pty pair is owned by pty_ (fake_pty_write.h), constructed
        // before this body runs; a setup failure throws from there with
        // nothing left open (issue #387).
        reader_ = std::thread([this] { run(); });
    }

    ~FakeGeminiPdh() {
        stop_.store(true);
        if (reader_.joinable()) {
            reader_.join();
        }
    }

    FakeGeminiPdh(const FakeGeminiPdh&) = delete;
    FakeGeminiPdh& operator=(const FakeGeminiPdh&) = delete;

    std::string slave_path() const { return pty_.slave_path(); }
    /// The keep-alive slave fd: shares the driver's termios, so a test can read
    /// back (or retune, as another program would) the line settings (#1202).
    int keepalive_fd() const { return pty_.keepalive_fd(); }

    std::vector<std::string> commands() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return commands_;
    }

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

    bool received(const std::string& exact) const {
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto& c : commands_) {
            if (c == exact) return true;
        }
        return false;
    }

    // --- Fake hardware state (readable/settable by tests) ---

    void set_firmware(int version) { firmware_.store(version); }
    /// Status frames report the AHT20 and DS18B20 as detached (A0T0) instead of attached (A1T1).
    void set_sensors_attached(bool attached) { sensors_attached_.store(attached); }
    /// One shot, then spent: the reply to the next ">H#" identity handshake (the only command that spends it; the
    /// driver's connect sends it first) is held for @p delay. A connect waiting on that reply stays open that long;
    /// used by the contract sweep to make Connecting observable.
    void hold_next_reply(std::chrono::milliseconds delay) { hold_ms_.store(static_cast<int>(delay.count())); }

    void set_input_voltage(double v) {
        std::lock_guard<std::mutex> lock(mutex_);
        input_voltage_ = v;
    }
    /// 0 disables streaming (reply-only firmware model, the default).
    void set_stream_interval(std::chrono::milliseconds interval) {
        stream_ms_.store(static_cast<int>(interval.count()));
    }
    /// The reply to ">H#"; the Advanced 3's by default.
    void set_handshake(std::string reply) {
        std::lock_guard<std::mutex> lock(mutex_);
        handshake_ = std::move(reply);
    }
    /// Answer exactly @p cmd (">H#", ">V#" or ">G#") with @p reply from now on: a frame the wrapper cannot parse.
    /// An empty @p reply restores the normal answer.
    void set_reply_override(const std::string& cmd, const std::string& reply) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (reply.empty()) {
            overrides_.erase(cmd);
        } else {
            overrides_[cmd] = reply;
        }
    }
    /// What the status frame reports as DEW6 (6) or DEW7 (7) enabled, as the hub's own setup would leave it.
    void set_dew_enabled(int channel, bool on) {
        std::lock_guard<std::mutex> lock(mutex_);
        dew_enabled_[static_cast<std::size_t>(channel - 6)] = on;
    }
    /// Put @p bytes on the line as the hub would send them unasked (a stray frame, CR/LF).
    void push_unsolicited(const std::string& bytes) { pty_write_bounded(pty_.master_fd(), bytes, stop_); }
    /// Muted: commands are still recorded but nothing is ever sent back
    /// (a hung MCU / broken RX line). Writes keep succeeding at the fd level.
    void set_muted(bool muted) { muted_.store(muted); }
    /// Model a real UART at the wrong line speed (#1202): while enabled and
    /// the slave's baud (read through the keep-alive fd, which shares the
    /// driver's termios) is not the hub's 19200, every reply is lost and the
    /// line carries continuous garbage with no '#', so the driver's reader
    /// never sees a quiet read window. Off by default: the keep-alive starts
    /// at the pty's default speed, so enable it only after the driver
    /// connected.
    void set_garble_at_wrong_baud(bool on) { garble_at_wrong_baud_.store(on); }
    /// Retune the line the way another program would (#1202): @p baud, and
    /// VMIN=1/VTIME=0, through the keep-alive fd. With the garble mode on, the
    /// garbage starts in this same call, so the driver's reader never gets a
    /// quiet window between the retune and the noise.
    void retune(speed_t baud) {
        struct termios tty {};
        if (tcgetattr(pty_.keepalive_fd(), &tty) != 0) return;
        cfsetispeed(&tty, baud);
        cfsetospeed(&tty, baud);
        tty.c_cc[VMIN] = 1;
        tty.c_cc[VTIME] = 0;
        tcsetattr(pty_.keepalive_fd(), TCSANOW, &tty);
        if (wrong_baud()) flood_garbage();
    }
    /// The slave's current output speed (B19200 once the driver configured it).
    speed_t line_baud() const {
        struct termios tty {};
        if (tcgetattr(pty_.keepalive_fd(), &tty) != 0) return 0;
        return cfgetospeed(&tty);
    }

    /// Tear the pty down underneath the driver: the master side closes, so
    /// the driver's writes on the slave fail with EIO and its reads return 0
    /// at once from here on (what a USB re-enumeration / unplug looks like,
    /// issue #237; the early 0 is issue #772). Not
    /// reversible; the fake only records commands received before the cut,
    /// and slave_path() is empty afterwards (copy it first if the test still
    /// needs it).
    void sever_link() {
        stop_.store(true);
        if (reader_.joinable()) {
            reader_.join();
        }
        pty_.sever();
    }

    bool output(int channel) const {  // 1..11 wire channel
        std::lock_guard<std::mutex> lock(mutex_);
        return outputs_[static_cast<std::size_t>(channel)];
    }
    int dew_mode(int channel) const {  // 6 or 7
        std::lock_guard<std::mutex> lock(mutex_);
        return dew_mode_[static_cast<std::size_t>(channel - 6)];
    }
    int dew_manual_pwm(int channel) const {
        std::lock_guard<std::mutex> lock(mutex_);
        return dew_pwm_[static_cast<std::size_t>(channel - 6)];
    }
    bool dew_enabled(int channel) const {
        std::lock_guard<std::mutex> lock(mutex_);
        return dew_enabled_[static_cast<std::size_t>(channel - 6)];
    }

private:
    std::string handshake() {
        std::lock_guard<std::mutex> lock(mutex_);
        return handshake_;
    }
    std::string handshake_ = "*HGeminiPowerBoxPlusAdv3#";
    void run() {
        std::string pending;
        char buf[64];
        auto last_stream = std::chrono::steady_clock::now();
        bool was_garbling = false;
        while (!stop_.load()) {
            struct pollfd pfd {};
            pfd.fd = pty_.master_fd();
            pfd.events = POLLIN;
            const bool garbling = wrong_baud();
            if (was_garbling && !garbling) {
                // The noise ends at a frame boundary, so the next reply is not
                // glued onto the tail of the garbage.
                pty_write_bounded(pty_.master_fd(), std::string("#"), stop_);
            }
            was_garbling = garbling;
            const int r = poll(&pfd, 1, garbling ? 1 : 10);
            if (r > 0) {
                const ssize_t n = read(pty_.master_fd(), buf, sizeof(buf));
                for (ssize_t i = 0; i < n; ++i) {
                    const char ch = buf[i];
                    if (ch == '\r' || ch == '\n') {
                        continue;  // the driver terminates commands with "\n" after the '#'
                    }
                    pending += ch;
                    if (ch == '#') {
                        handle(pending);
                        pending.clear();
                    }
                }
            }
            if (garbling) {
                flood_garbage();
            }
            const int stream_ms = stream_ms_.load();
            if (stream_ms > 0) {
                const auto now = std::chrono::steady_clock::now();
                if (now - last_stream >= std::chrono::milliseconds(stream_ms)) {
                    last_stream = now;
                    send(status_frame());
                }
            }
        }
    }

    bool wrong_baud() const { return garble_at_wrong_baud_.load() && line_baud() != B19200; }

    // Fill the slave's input queue with bytes that never form a frame. The
    // master is non-blocking (PtyPair), so this stops at EAGAIN.
    void flood_garbage() {
        static const std::string junk(512, 'x');
        for (int i = 0; i < 64 && !stop_.load(); ++i) {
            const ssize_t n = ::write(pty_.master_fd(), junk.data(), junk.size());
            if (n <= 0) break;
        }
    }

    void send(const std::string& reply) {
        if (muted_.load() || wrong_baud()) return;
        pty_write_bounded(pty_.master_fd(), reply, stop_);
    }

    // Vendor layout: "*G" + DC2..5 digits + 'U' + USB A..F digits + 'A' aht +
    // 'T' ds18 + 'D' dew6 enabled + 'M' dew6 mode + 'D' dew7 enabled + 'M'
    // dew7 mode + 'B' dew6 pwm + 'C' dew7 pwm + 'S' lens + 'H' ambient + 'V'
    // humidity + 'P' dew point + 'D' volts + 'C' amps + 'B' watts + '#'.
    std::string status_frame() const {
        std::lock_guard<std::mutex> lock(mutex_);
        std::string f = "*G";
        for (int ch = 2; ch <= 5; ++ch) f += outputs_[static_cast<std::size_t>(ch)] ? '1' : '0';
        f += 'U';
        for (int ch = 6; ch <= 11; ++ch) f += outputs_[static_cast<std::size_t>(ch)] ? '1' : '0';
        f += sensors_attached_.load() ? "A1T1" : "A0T0";
        f += "D" + std::string(dew_enabled_[0] ? "1" : "0") + "M" + std::to_string(dew_mode_[0]);
        f += "D" + std::string(dew_enabled_[1] ? "1" : "0") + "M" + std::to_string(dew_mode_[1]);
        f += "B" + std::to_string(dew_pwm_[0]) + "C" + std::to_string(dew_pwm_[1]);
        f += "S12.5H21.3V45.2P8.9";
        char tail[48];
        std::snprintf(tail, sizeof(tail), "D%.2fC0.85B11.2#", input_voltage_);
        f += tail;
        return f;
    }

    void handle(const std::string& cmd) {
        std::optional<std::string> forced;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            commands_.push_back(cmd);
            if (const auto it = overrides_.find(cmd); it != overrides_.end()) forced = it->second;
        }
        if (forced) {
            send(*forced);
            return;
        }
        if (cmd == ">H#") {
            if (const int hold_ms = hold_ms_.exchange(0); hold_ms > 0)
                alpacacore::test::connect_hold(std::chrono::milliseconds(hold_ms));  // connect_hold_gate.h
            send(handshake());
            return;
        }
        if (cmd == ">V#") {
            send("*V" + std::to_string(firmware_.load()) + "#");
            return;
        }
        if (cmd == ">G#") {
            send(status_frame());
            return;
        }
        // Set commands: mutate state, no acknowledgement.
        std::lock_guard<std::mutex> lock(mutex_);
        if (cmd.size() >= 4 && (cmd[1] == 'O' || cmd[1] == 'C')) {
            const int ch = std::atoi(cmd.c_str() + 2);
            if (ch >= 1 && ch <= 11) outputs_[static_cast<std::size_t>(ch)] = (cmd[1] == 'O');
        } else if (cmd.size() >= 4 && (cmd[1] == 'X' || cmd[1] == 'Y')) {
            dew_pwm_[cmd[1] == 'X' ? 0 : 1] = std::atoi(cmd.c_str() + 2);
        } else if (cmd.size() == 5 && cmd[1] == 'Z') {
            const int idx = cmd[2] - '1';
            if (idx == 0 || idx == 1) dew_enabled_[static_cast<std::size_t>(idx)] = (cmd[3] == '1');
        } else if (cmd.size() == 5 && cmd[1] == 'M') {
            const int idx = cmd[2] - '1';
            if (idx == 0 || idx == 1) dew_mode_[static_cast<std::size_t>(idx)] = cmd[3] - '0';
        }
    }

    PtyPair pty_;
    std::thread reader_;
    std::atomic<bool> stop_{false};
    std::atomic<int> hold_ms_{0};
    std::atomic<int> firmware_{308};
    std::atomic<bool> sensors_attached_{true};
    std::atomic<int> stream_ms_{0};
    std::atomic<bool> muted_{false};
    std::atomic<bool> garble_at_wrong_baud_{false};

    mutable std::mutex mutex_;
    std::vector<std::string> commands_;
    std::map<std::string, std::string> overrides_;  // set_reply_override()
    std::array<bool, 12> outputs_{{false, true, true, true, true, true, true, true, true, true, true, true}};
    std::array<int, 2> dew_mode_{{1, 1}};  // Manual, Manual
    std::array<int, 2> dew_pwm_{{0, 0}};
    std::array<bool, 2> dew_enabled_{{false, false}};
    double input_voltage_ = 13.1;
};

}  // namespace alpacacore::test
