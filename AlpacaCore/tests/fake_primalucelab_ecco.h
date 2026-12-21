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

#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdio>
#include <exception>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "connect_hold_gate.h"
#include "fake_pty_write.h"

namespace alpacacore::test {

// A PrimaLuceLab ECCO2 on its USB port (9600 8N1 in life; a pty here). Every request is a text ending in '!' and
// CR; "#GW!" is answered with one packet line in the shape the rig's module sent (2026-12-07, firmware 2.0):
//   #ECCO2;FW 2.0;Ls 1;Sn ECCO2FAKE01;St 0;Ta 2212;Ha 3951;Pa 97226;T1 2115;T2 2236;T3 2203; ER 0000 0000 0000!
// followed by CR LF. Values are hundredths. On firmware 2.0 T1 is the probe on port 7 and T3 the one on port 5; on
// firmware "1.0" the probes are sent as T5..T7 instead. Every other request is recorded and gets no reply, so a
// test sees a calibrate (#CA!) or LED (#SL...) command the driver must never send.
// set_quick_read_error(true) models what the rig's module did (2026-12-07): a #GW! within 1 s (real time) of the
// previous one is answered with Ta 1.23 degC low, one more step for each further quick read. lose_replies(n): the
// module takes the next n #GW! (they count for the quick-read error) and their replies never reach the host.
// KNOWN PARITY GAPS: the module's own answers to #CA! and #SL are not modelled (the driver never sends them); the
// ER field is a constant; St holds whatever the test sets, it does not follow a plugged or unplugged probe.
class FakePrimaLuceLabEcco {
public:
    FakePrimaLuceLabEcco() : pty_("FakePrimaLuceLabEcco"), worker_([this] { run(); }) {}
    ~FakePrimaLuceLabEcco() {
        stop_.store(true);
        gate_cv_.notify_all();
        if (worker_.joinable()) worker_.join();
    }

    FakePrimaLuceLabEcco(const FakePrimaLuceLabEcco&) = delete;
    FakePrimaLuceLabEcco& operator=(const FakePrimaLuceLabEcco&) = delete;

    bool ok() const { return pty_.master_fd() >= 0; }
    std::string slave_path() const { return pty_.slave_path(); }

    // A USB unplug: the worker stops and the pty master closes (PtyPair::sever()). Not reversible.
    void sever_link() {
        stop_.store(true);
        gate_cv_.notify_all();
        if (worker_.joinable()) worker_.join();
        pty_.sever();
    }

    // No reply to anything while muted (a module that stays plugged in and stops answering).
    void set_muted(bool muted) { muted_.store(muted); }

    // Every #GW! is answered with this line (CR LF appended) instead of the packet: another device on the port.
    void set_foreign_reply(std::optional<std::string> line) {
        std::lock_guard<std::mutex> lock(mutex_);
        foreign_ = std::move(line);
    }

    void set_firmware(std::string firmware) {
        std::lock_guard<std::mutex> lock(mutex_);
        firmware_ = std::move(firmware);
    }
    void set_status(int status) {
        std::lock_guard<std::mutex> lock(mutex_);
        status_ = status;
    }
    // The raw fields as sent, so a test can send "N.A." or "--". Hundredths, as the module sends them.
    void set_ambient(std::string ta, std::string ha, std::string pa) {
        std::lock_guard<std::mutex> lock(mutex_);
        ta_ = std::move(ta);
        ha_ = std::move(ha);
        pa_ = std::move(pa);
    }
    // The three probe fields in send order (T1, T2, T3 on firmware 2.0; T5, T6, T7 on 1.0).
    void set_probe_fields(std::string first, std::string second, std::string third) {
        std::lock_guard<std::mutex> lock(mutex_);
        probes_[0] = std::move(first);
        probes_[1] = std::move(second);
        probes_[2] = std::move(third);
    }

    // Ta 123 hundredths low per #GW! sent within @p window of the previous one (off by default). The rig's module
    // showed it at 1 s; a wider window gives a test margin over the driver's 1 s reply timeout.
    void set_quick_read_error(bool on, std::chrono::milliseconds window = std::chrono::seconds(1)) {
        std::lock_guard<std::mutex> lock(mutex_);
        quick_read_error_ = on;
        quick_window_ = window;
    }

    // The next @p count #GW! reach the module, and their replies are lost on the way back.
    void lose_replies(int count) { lost_replies_.store(count); }

    // One-shot: the next #GW! is answered after @p delay (the contract sweep's connect hold; the reply timeout is
    // 1 s, so a hold under it delays the handshake without failing it).
    void hold_next_reply(std::chrono::milliseconds delay) { hold_ms_.store(static_cast<int>(delay.count())); }

    // One-shot: the next #GW! is held unanswered until release_gate() (or a sever), so a test can act while the
    // driver waits on that reply.
    void gate_next() {
        std::lock_guard<std::mutex> lock(gate_mutex_);
        gate_armed_ = true;
        gate_reached_ = false;
        gate_open_ = false;
    }
    bool wait_gate_reached(std::chrono::milliseconds bound) {
        std::unique_lock<std::mutex> lock(gate_mutex_);
        return gate_cv_.wait_for(lock, bound, [this] { return gate_reached_; });
    }
    void release_gate() {
        {
            std::lock_guard<std::mutex> lock(gate_mutex_);
            gate_open_ = true;
        }
        gate_cv_.notify_all();
    }

    // Requests seen, each without its '!' and CR ("#GW", "#CA", ...).
    std::vector<std::string> requests() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return requests_;
    }
    int count(const std::string& request) const {
        std::lock_guard<std::mutex> lock(mutex_);
        return static_cast<int>(std::count(requests_.begin(), requests_.end(), request));
    }
    // Every request other than #GW!.
    int other_requests() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return static_cast<int>(
            std::count_if(requests_.begin(), requests_.end(), [](const std::string& r) { return r != "#GW"; }));
    }
    bool wait_for_requests(std::size_t n, std::chrono::milliseconds bound) const {
        std::unique_lock<std::mutex> lock(mutex_);
        return requests_cv_.wait_for(lock, bound, [this, n] { return requests_.size() >= n; });
    }

    // The packet line the next #GW! gets, without CR LF.
    std::string packet() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return packet_locked();
    }

private:
    std::string packet_locked() const {
        std::string ta = ta_;
        if (quick_steps_ > 0) {
            try {
                ta = std::to_string(std::stoi(ta_) - 123 * quick_steps_);
            } catch (const std::exception&) {
                // "N.A." and the like are sent as they are
            }
        }
        const bool v2 = firmware_ == "2.0";
        const char* keys[3] = {v2 ? "T1" : "T5", v2 ? "T2" : "T6", v2 ? "T3" : "T7"};
        std::string line = "#ECCO2;FW " + firmware_ + ";Ls 1;Sn ECCO2FAKE01;St " + std::to_string(status_) + ";Ta " +
                           ta + ";Ha " + ha_ + ";Pa " + pa_;
        for (int i = 0; i < 3; ++i) line += std::string(";") + keys[i] + " " + probes_[static_cast<std::size_t>(i)];
        return line + "; ER 0000 0000 0000!";
    }

    void run() {
        std::string buffer;
        while (!stop_.load()) {
            struct pollfd descriptor {};
            descriptor.fd = pty_.master_fd();
            descriptor.events = POLLIN;
            if (::poll(&descriptor, 1, 20) <= 0 || (descriptor.revents & POLLIN) == 0) continue;
            char bytes[128];
            const ssize_t count = ::read(pty_.master_fd(), bytes, sizeof(bytes));
            if (count <= 0) continue;
            buffer.append(bytes, static_cast<std::size_t>(count));
            for (;;) {
                const std::size_t end = buffer.find('\r');
                if (end == std::string::npos) break;
                std::string request = buffer.substr(0, end);
                buffer.erase(0, end + 1);
                request.erase(std::remove(request.begin(), request.end(), '\n'), request.end());
                if (!request.empty() && request.back() == '!') request.pop_back();
                if (request.empty()) continue;
                handle(request);
            }
        }
    }

    void handle(const std::string& request) {
        if (request == "#GW") {
            hold_at_gate();
            if (const int hold = hold_ms_.exchange(0); hold > 0) {
                alpacacore::test::connect_hold(std::chrono::milliseconds(hold));  // connect_hold_gate.h
            }
        }
        std::string reply;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            requests_.push_back(request);
            requests_cv_.notify_all();
            if (request != "#GW" || muted_.load()) return;
            const auto now = std::chrono::steady_clock::now();
            const bool quick = last_read_ && now - *last_read_ < quick_window_;
            last_read_ = now;
            quick_steps_ = quick_read_error_ && quick ? quick_steps_ + 1 : 0;
            reply = (foreign_ ? *foreign_ : packet_locked()) + "\r\n";
            if (lost_replies_.load() > 0) {
                lost_replies_.fetch_sub(1);
                return;
            }
        }
        static_cast<void>(pty_write_bounded(pty_.master_fd(), reply.data(), reply.size(), stop_));
    }

    // Bounded by stop_, so a test that never releases cannot hang the destructor.
    void hold_at_gate() {
        std::unique_lock<std::mutex> lock(gate_mutex_);
        if (!gate_armed_) return;
        gate_armed_ = false;
        gate_reached_ = true;
        gate_cv_.notify_all();
        while (!gate_open_ && !stop_.load()) gate_cv_.wait_for(lock, std::chrono::milliseconds(20));
    }

    mutable std::mutex mutex_;
    mutable std::condition_variable requests_cv_;
    std::vector<std::string> requests_;
    std::string firmware_ = "2.0";
    int status_ = 0;
    std::string ta_ = "2212";
    std::string ha_ = "3951";
    std::string pa_ = "97226";
    std::string probes_[3] = {"2115", "2236", "2203"};
    std::optional<std::string> foreign_;
    bool quick_read_error_ = false;
    int quick_steps_ = 0;
    std::chrono::milliseconds quick_window_{std::chrono::seconds(1)};
    std::atomic<int> lost_replies_{0};
    std::optional<std::chrono::steady_clock::time_point> last_read_;
    std::mutex gate_mutex_;
    std::condition_variable gate_cv_;
    bool gate_armed_ = false;
    bool gate_reached_ = false;
    bool gate_open_ = false;
    std::atomic<int> hold_ms_{0};
    std::atomic<bool> muted_{false};
    std::atomic<bool> stop_{false};
    PtyPair pty_;
    std::thread worker_;
};

}  // namespace alpacacore::test
