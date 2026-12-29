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
#include <cstdint>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "connect_hold_gate.h"
#include "fake_pty_write.h"

namespace alpacacore::test {

// An SVBONY SV242 focuser on its USB port (a pty here), as AlpacaCore/external/SVBONY-SV242/SV242-protocol.md
// describes the wire. It does its own framing, so a framing mistake in the wrapper is not repeated here.
// The motor moves steps_per_poll toward its target on each "is moving" request, so a move takes no real time.
// Defaults: firmware 2.3.0, position 1000, max position 60000, 23.50 degC.
// KNOWN PARITY GAPS: written from the vendor driver, not from a unit. A restart when the port opens, the real motor's
// timing, and what clears a fault are not modelled.
class FakeSvbonySv242 {
public:
    struct Request {
        std::uint8_t command;
        std::string data;
    };

    FakeSvbonySv242() : pty_("FakeSvbonySv242"), worker_([this] { run(); }) {}
    ~FakeSvbonySv242() {
        stop_.store(true);
        if (worker_.joinable()) worker_.join();
    }
    FakeSvbonySv242(const FakeSvbonySv242&) = delete;
    FakeSvbonySv242& operator=(const FakeSvbonySv242&) = delete;

    std::string slave_path() const { return pty_.slave_path(); }
    // A USB unplug. Not reversible.
    void sever_link() { pty_.sever(); }

    // Every request with a good checksum, in wire order.
    std::vector<Request> requests() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return requests_;
    }
    int count(std::uint8_t command) const {
        std::lock_guard<std::mutex> lock(mutex_);
        return static_cast<int>(
            std::count_if(requests_.begin(), requests_.end(), [&](const Request& r) { return r.command == command; }));
    }
    int bad_frames() const { return bad_frames_.load(); }

    int position() const { return position_.load(); }
    void set_position(int position) { position_.store(position); }
    void set_max_position(int max) { max_position_.store(max); }
    // 0 = a motor that never gets there while it says it moves.
    void set_steps_per_poll(int steps) { steps_.store(steps); }
    // The motor stops where it is; with @p flags the state is "fault" and the diagnostics carry them.
    void stop_motor() { moving_.store(false); }
    void fault_motor(std::uint8_t flags) {
        flags_.store(flags);
        fault_.store(true);
        moving_.store(false);
    }
    // The raw reply; 0xFFFFFFFF is "no reading".
    void set_temperature_raw(std::uint32_t raw) { temperature_.store(raw); }
    void set_refuse_moves(bool refuse) { refuse_moves_.store(refuse); }

    // Requests are taken and acted on, and nothing is answered.
    void set_muted(bool muted) { muted_.store(muted); }
    // The same for one command.
    void mute(std::uint8_t command) {
        edit([&] { silent_.insert(command); });
    }
    void unmute(std::uint8_t command) {
        edit([&] { silent_.erase(command); });
    }
    // The command is answered with an error frame.
    void fail(std::uint8_t command) {
        edit([&] { failing_.insert(command); });
    }
    // The command's reply comes one byte short, in a good frame.
    void shorten(std::uint8_t command) {
        edit([&] { short_.insert(command); });
    }
    // These bytes go out ahead of every reply.
    void set_noise(std::string noise) {
        edit([&] { noise_ = std::move(noise); });
    }
    // One shot: the next reply is held this long.
    void hold_next_reply(std::chrono::milliseconds delay) { hold_ms_.store(static_cast<int>(delay.count())); }

    static std::string frame(std::uint8_t command, const std::string& data) {
        std::string out{'\x21', '\xAB', static_cast<char>(5 + data.size()), static_cast<char>(command)};
        out += data;
        unsigned sum = 0;
        for (const char c : out) sum += static_cast<unsigned char>(c);
        out += static_cast<char>(sum % 256);
        return out;
    }
    static std::string int32(std::uint32_t v) {
        return {static_cast<char>(v >> 24), static_cast<char>(v >> 16), static_cast<char>(v >> 8),
                static_cast<char>(v)};
    }

private:
    template <typename Fn>
    void edit(Fn&& fn) {
        std::lock_guard<std::mutex> lock(mutex_);
        fn();
    }

    void run() {
        std::string in;
        while (!stop_.load()) {
            pollfd pfd{pty_.master_fd(), POLLIN, 0};
            if (poll(&pfd, 1, 20) <= 0) continue;
            char buf[128];
            const ssize_t n = read(pty_.master_fd(), buf, sizeof(buf));
            if (n <= 0) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }
            in.append(buf, static_cast<std::size_t>(n));
            while (in.size() >= 5) {
                const std::size_t length = static_cast<unsigned char>(in[2]);
                if (in[0] != '\x21' || in[1] != '\xAB' || length < 5 || length > 64) {
                    ++bad_frames_;
                    in.erase(0, 1);
                    continue;
                }
                if (in.size() < length) break;
                const std::string data = in.substr(4, length - 5);
                const auto command = static_cast<std::uint8_t>(in[3]);
                if (frame(command, data) == in.substr(0, length)) {
                    handle(command, data);
                } else {
                    ++bad_frames_;
                }
                in.erase(0, length);
            }
        }
    }

    void handle(std::uint8_t command, const std::string& data) {
        std::string reply;
        switch (command) {
            case 0x09:
                reply = int32(temperature_.load());
                break;
            case 0x0A:
                reply = {'\x02', '\x03', '\x00'};
                break;
            case 0x0B:
                moving_.store(false);
                break;
            case 0x0C: {
                std::int32_t target = 0;
                for (const char c : data) target = (target << 8) | static_cast<unsigned char>(c);
                const bool ok = !refuse_moves_.load() && target >= 0 && target <= max_position_.load();
                if (ok) {
                    target_.store(target);
                    fault_.store(false);
                    moving_.store(target != position_.load());
                }
                reply = {ok ? '\x01' : '\x00'};
                break;
            }
            case 0x0F:
                reply = int32(static_cast<std::uint32_t>(position_.load())) +
                        int32(static_cast<std::uint32_t>(max_position_.load())) + int32(100) + int32(2000);
                reply += fault_.load() ? '\x02' : (moving_.load() ? '\x01' : '\x00');
                reply += '\x00';
                reply += '\x01';
                break;
            case 0x14:
                step();
                reply = {moving_.load() ? '\x01' : '\x00'};
                break;
            case 0x15:
                reply = {'\x00', '\x00', static_cast<char>(flags_.load())};
                break;
            default:
                break;
        }
        std::string out;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            requests_.push_back({command, data});
            if (muted_.load() || silent_.count(command) != 0) return;
            if (short_.count(command) != 0 && !reply.empty()) reply.pop_back();
            out = noise_ + (failing_.count(command) != 0 ? frame(0xEE, {}) : frame(command, reply));
        }
        if (const int hold = hold_ms_.exchange(0); hold > 0) connect_hold(std::chrono::milliseconds(hold));
        pty_write_bounded(pty_.master_fd(), out, stop_);
    }

    void step() {
        if (!moving_.load()) return;
        const int at = position_.load();
        const int target = target_.load();
        const int next = at + std::clamp(target - at, -steps_.load(), steps_.load());
        position_.store(next);
        if (next == target) moving_.store(false);
    }

    PtyPair pty_;
    mutable std::mutex mutex_;
    std::vector<Request> requests_;
    std::set<std::uint8_t> silent_;
    std::set<std::uint8_t> failing_;
    std::set<std::uint8_t> short_;
    std::string noise_;
    std::atomic<bool> stop_{false};
    std::atomic<bool> muted_{false};
    std::atomic<bool> refuse_moves_{false};
    std::atomic<bool> moving_{false};
    std::atomic<bool> fault_{false};
    std::atomic<std::uint8_t> flags_{0};
    std::atomic<int> position_{1000};
    std::atomic<int> target_{1000};
    std::atomic<int> max_position_{60000};
    std::atomic<int> steps_{1000};
    std::atomic<int> bad_frames_{0};
    std::atomic<int> hold_ms_{0};
    std::atomic<std::uint32_t> temperature_{27850};
    std::thread worker_;  // last: it reads the members above
};

}  // namespace alpacacore::test
