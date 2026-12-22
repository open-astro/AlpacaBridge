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

#include <alpacacore/util/task_clock.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "connect_hold_gate.h"
#include "fake_pty_write.h"

namespace alpacacore::test {

// An SVBONY SV241 Pro on its USB port (115200 8N1 in life; a pty here), as issue #3349 describes the vendor driver's
// wire: 6-byte requests "24 06 CMD P1 P2 CK", checksum = sum of bytes 0..4 % 255 (a sum of 255 is 0x00). Value reads
// (03..07) get an 8-byte reply "24 08 CMD <big-endian int32> CK", the status read (08) a 14-byte one, and a Set (01)
// no reply at all: it changes the outputs. A request with a bad checksum is recorded and ignored.
// Defaults: 12.30 V in, power raw 250, ambient 20.00 degC, humidity 45.00 %, lens 18.50 degC, every output off.
//
// The reset, as the rig's box showed it (2026-12-09): the ESP32 is held in reset while DTR and RTS are high and boots
// when they drop, and Linux's ch341 raises them at an open with a saved speed other than B0, or on a change from B0. A
// pty has no modem lines, so the fake reads the line speed the slave is set to instead: any speed but B0 is "lines
// up" (held in reset: nothing is answered), and the change to B0 is the drop (a boot: the boot text and the banner
// are sent unprompted, the outputs go to their power-on state, and for warmup() the value reads send the start-up
// placeholders). A new fake starts at the pty's default speed, so it is held in reset until a driver parks it at B0,
// as a freshly plugged box is restarted by the first open.
// KNOWN PARITY GAPS: the box's real timing, its "all on/off" requests (FE/FF), what it sends for an unplugged lens
// probe, and its real power-on outputs (all on, PWM2 80 on the rig; whether it restores the last state is not known)
// are not modelled: a boot keeps the outputs unless set_power_on_outputs() says otherwise.
class FakeSvbonySv241 {
public:
    struct Request {
        std::uint8_t command;
        std::uint8_t p1;
        std::uint8_t p2;
    };

    FakeSvbonySv241() : pty_("FakeSvbonySv241"), worker_([this] { run(); }) {}
    ~FakeSvbonySv241() {
        stop_.store(true);
        gate_cv_.notify_all();
        if (worker_.joinable()) worker_.join();
    }

    FakeSvbonySv241(const FakeSvbonySv241&) = delete;
    FakeSvbonySv241& operator=(const FakeSvbonySv241&) = delete;

    bool ok() const { return pty_.master_fd() >= 0; }
    std::string slave_path() const { return pty_.slave_path(); }

    static std::uint8_t checksum(const std::uint8_t* bytes, std::size_t n) {
        unsigned sum = 0;
        for (std::size_t i = 0; i < n; ++i) sum += bytes[i];
        return static_cast<std::uint8_t>(sum % 255);  // the box's rule (rig): a sum of 255 is 0x00
    }

    // A USB unplug: the worker stops and the pty master closes (PtyPair::sever()). Not reversible.
    void sever_link() {
        stop_.store(true);
        gate_cv_.notify_all();
        if (worker_.joinable()) worker_.join();
        pty_.sever();
    }

    // Where the box is unplugged by itself: when the next restart raises the lines, or halfway through the boot text
    // that follows it. The worker closes the pty master there, so the driver's next line change or read fails as a
    // pulled cable does (EIO). Read slave_path() before arming it: the unplug clears it.
    enum class Unplug { Never, AtReset, MidBoot };
    void unplug_at(Unplug when) { unplug_at_.store(when); }

    // No reply to anything while muted (a box that stays plugged in and stops answering). Sets still apply.
    void set_muted(bool muted) { muted_.store(muted); }
    // Sets are recorded but change nothing (a box that ignores writes).
    void set_ignore_sets(bool ignore) { ignore_sets_.store(ignore); }
    // The next @p count reads are answered with ESP32 boot text instead of a reply (a box that just reset).
    void boot_next(int count) { boot_replies_.store(count); }
    // No reply to anything until the next boot (a box that has hung; a restart recovers it).
    void set_hung(bool hung) { hung_.store(hung); }
    // The outputs a boot sets.
    void set_power_on_outputs(std::array<std::uint8_t, 10> outputs) {
        std::lock_guard<std::mutex> lock(mutex_);
        power_on_ = outputs;
    }
    // How long after a boot the value reads send the start-up placeholders.
    void set_warmup(std::chrono::milliseconds warmup) {
        std::lock_guard<std::mutex> lock(mutex_);
        warmup_ = warmup;
    }
    // The value reads send the start-up placeholders for this long from now, with no restart over USB (the box's
    // 12 V input was cycled while the port stayed parked).
    void start_warmup(std::chrono::milliseconds warmup) {
        std::lock_guard<std::mutex> lock(mutex_);
        warm_until_ = now() + warmup;
    }
    // Measure the warm-up on the driver's clock instead of steady_clock, so a FakeTaskClock's virtual time ends it as
    // the driver's warm-up retries pass. Set it before the first boot; the clock must outlive the fake's use of it.
    void use_clock(const alpacacore::util::TaskClock& clock) { clock_.store(&clock); }
    // What a boot prints after the ESP32 boot text; empty for none.
    void set_banner(std::string banner) {
        std::lock_guard<std::mutex> lock(mutex_);
        banner_ = std::move(banner);
    }
    int boots() const { return boots_.load(); }
    bool in_reset() const { return in_reset_.load(); }
    bool wait_for_boots(int n, std::chrono::milliseconds bound) const {
        const auto end = std::chrono::steady_clock::now() + bound;
        while (boots_.load() < n) {
            if (std::chrono::steady_clock::now() >= end) return false;
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        return true;
    }

    // Every read is answered with these bytes instead (another device on the port).
    void set_foreign_reply(std::optional<std::string> bytes) {
        std::lock_guard<std::mutex> lock(mutex_);
        foreign_ = std::move(bytes);
    }
    // ESP32-style noise before every reply.
    void set_reply_prefix(std::string prefix) {
        std::lock_guard<std::mutex> lock(mutex_);
        prefix_ = std::move(prefix);
    }

    void set_raw(std::uint8_t command, std::int32_t raw) {
        std::lock_guard<std::mutex> lock(mutex_);
        raw_[command] = raw;
    }
    void set_port(int index, bool on) {
        std::lock_guard<std::mutex> lock(mutex_);
        outputs_[static_cast<std::size_t>(index)] = on ? 0xFF : 0x00;
    }
    // Status bytes 3..12 as the box would send them (DC1..DC7, adjustable, PWM1, PWM2).
    void set_status_byte(int index, std::uint8_t value) {
        std::lock_guard<std::mutex> lock(mutex_);
        outputs_[static_cast<std::size_t>(index)] = value;
    }
    std::array<std::uint8_t, 10> status_bytes() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return outputs_;
    }

    // One-shot: the next read is answered after @p delay (the contract sweep's connect hold).
    void hold_next_reply(std::chrono::milliseconds delay) { hold_ms_.store(static_cast<int>(delay.count())); }

    // One-shot: the next read is held unanswered until release_gate() (or a sever).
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

    std::vector<Request> requests() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return requests_;
    }
    int count(std::uint8_t command) const {
        std::lock_guard<std::mutex> lock(mutex_);
        return static_cast<int>(std::count_if(requests_.begin(), requests_.end(),
                                              [command](const Request& r) { return r.command == command; }));
    }
    // Every Set request seen, in order.
    std::vector<Request> sets() const {
        std::lock_guard<std::mutex> lock(mutex_);
        std::vector<Request> out;
        for (const auto& r : requests_) {
            if (r.command == 0x01) out.push_back(r);
        }
        return out;
    }
    int bad_checksums() const { return bad_checksums_.load(); }
    bool wait_for_requests(std::size_t n, std::chrono::milliseconds bound) const {
        std::unique_lock<std::mutex> lock(mutex_);
        return requests_cv_.wait_for(lock, bound, [this, n] { return requests_.size() >= n; });
    }

private:
    static bool line_parked(int master_fd) {
        // On Linux a pty master's TCGETS reads the slave's settings.
        struct termios tty {};
        if (master_fd < 0 || tcgetattr(master_fd, &tty) != 0) return false;
        return cfgetospeed(&tty) == B0;
    }

    void check_lines() {
        const bool parked = line_parked(pty_.master_fd());
        if (parked == parked_) return;
        parked_ = parked;
        if (!parked) {
            in_reset_.store(true);  // the lines are up: the ESP32 is held in reset
            if (unplug_at_.load() == Unplug::AtReset) unplug_from_worker();
            return;
        }
        std::string text =
            "ets Jun  8 2016 00:22:57\r\n\r\nrst:0x1 (POWERON_RESET),boot:0x13 (SPI_FAST_FLASH_BOOT)\r\n"
            "load:0x3fff0030,len:1184\r\nentry 0x400805e4\r\n";
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (power_on_) outputs_ = *power_on_;
            warm_until_ = now() + warmup_;
            text += banner_;
        }
        hung_.store(false);
        in_reset_.store(false);
        boots_.fetch_add(1);
        if (unplug_at_.load() == Unplug::MidBoot) {
            static_cast<void>(pty_write_bounded(pty_.master_fd(), text.data(), text.size() / 2, stop_));
            unplug_from_worker();
            return;
        }
        static_cast<void>(pty_write_bounded(pty_.master_fd(), text.data(), text.size(), stop_));
    }

    // sever_link() from the worker itself: it cannot join itself, so it only stops and closes the pty master.
    void unplug_from_worker() {
        stop_.store(true);
        gate_cv_.notify_all();
        pty_.sever();
    }

    void run() {
        std::vector<std::uint8_t> buffer;
        while (!stop_.load()) {
            check_lines();
            struct pollfd descriptor {};
            descriptor.fd = pty_.master_fd();
            descriptor.events = POLLIN;
            if (::poll(&descriptor, 1, 20) <= 0 || (descriptor.revents & POLLIN) == 0) continue;
            std::uint8_t bytes[128];
            const ssize_t count = ::read(pty_.master_fd(), bytes, sizeof(bytes));
            if (count <= 0) continue;
            check_lines();                   // a change of speed that came with these bytes is applied before they are
            if (in_reset_.load()) continue;  // a box held in reset hears nothing
            buffer.insert(buffer.end(), bytes, bytes + count);
            for (;;) {
                const auto start = std::find(buffer.begin(), buffer.end(), std::uint8_t{0x24});
                buffer.erase(buffer.begin(), start);
                if (buffer.size() < 6) break;
                std::array<std::uint8_t, 6> frame{};
                std::copy_n(buffer.begin(), 6, frame.begin());
                if (frame[1] != 0x06) {  // not a frame start: drop the byte and look again
                    buffer.erase(buffer.begin());
                    continue;
                }
                buffer.erase(buffer.begin(), buffer.begin() + 6);
                if (checksum(frame.data(), 5) != frame[5]) {
                    bad_checksums_.fetch_add(1);
                    continue;
                }
                handle(frame[2], frame[3], frame[4]);
            }
        }
    }

    void handle(std::uint8_t command, std::uint8_t p1, std::uint8_t p2) {
        if (command != 0x01) {
            hold_at_gate();
            if (const int hold = hold_ms_.exchange(0); hold > 0) {
                alpacacore::test::connect_hold(std::chrono::milliseconds(hold));  // connect_hold_gate.h
            }
        }
        std::string reply;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            requests_.push_back({command, p1, p2});
            requests_cv_.notify_all();
            if (command == 0x01) {
                if (!ignore_sets_.load() && p1 < outputs_.size()) outputs_[p1] = p2;
                return;
            }
            if (muted_.load() || hung_.load()) return;
            if (boot_replies_.load() > 0) {
                boot_replies_.fetch_sub(1);
                reply = "ets Jun  8 2016 00:22:57\r\n\r\nrst:0x1 (POWERON_RESET),boot:0x13 (SPI_FAST_FLASH_BOOT)\r\n";
            } else if (foreign_) {
                reply = *foreign_;
            } else {
                reply = prefix_ + reply_locked(command);
            }
        }
        if (!reply.empty()) static_cast<void>(pty_write_bounded(pty_.master_fd(), reply.data(), reply.size(), stop_));
    }

    std::string reply_locked(std::uint8_t command) const {
        std::vector<std::uint8_t> r;
        if (command == 0x08) {
            r = {0x24, 0x0E, 0x08};
            r.insert(r.end(), outputs_.begin(), outputs_.end());
        } else if (command >= 0x03 && command <= 0x07) {
            const auto it = raw_.find(command);
            std::int32_t value = it == raw_.end() ? 0 : it->second;
            if (now() < warm_until_) value = (command == 0x03 || command == 0x07) ? 0 : 25600;
            const auto u = static_cast<std::uint32_t>(value);
            r = {0x24,
                 0x08,
                 command,
                 static_cast<std::uint8_t>(u >> 24),
                 static_cast<std::uint8_t>(u >> 16),
                 static_cast<std::uint8_t>(u >> 8),
                 static_cast<std::uint8_t>(u)};
        } else {
            return {};  // an unknown request gets no reply
        }
        r.push_back(checksum(r.data(), r.size()));
        return std::string(r.begin(), r.end());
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
    std::vector<Request> requests_;
    std::map<std::uint8_t, std::int32_t> raw_{{0x03, 1230}, {0x04, 27400}, {0x05, 27400}, {0x06, 29900}, {0x07, 250}};
    std::array<std::uint8_t, 10> outputs_{};
    std::optional<std::string> foreign_;
    std::string prefix_;
    std::atomic<int> bad_checksums_{0};
    std::atomic<int> boot_replies_{0};
    std::mutex gate_mutex_;
    std::condition_variable gate_cv_;
    bool gate_armed_ = false;
    bool gate_reached_ = false;
    bool gate_open_ = false;
    std::atomic<int> hold_ms_{0};
    std::atomic<bool> muted_{false};
    std::atomic<bool> hung_{false};
    std::atomic<Unplug> unplug_at_{Unplug::Never};
    std::atomic<int> boots_{0};
    std::optional<std::array<std::uint8_t, 10>> power_on_;
    std::chrono::milliseconds warmup_{0};
    std::chrono::steady_clock::time_point warm_until_{};
    std::atomic<const alpacacore::util::TaskClock*> clock_{nullptr};

    std::chrono::steady_clock::time_point now() const {
        const auto* clock = clock_.load();
        return clock != nullptr ? clock->now() : std::chrono::steady_clock::now();
    }
    std::string banner_ = "SV241Pro\r\nV1.3\r\n2025-12-18\r\n";
    std::atomic<bool> ignore_sets_{false};
    std::atomic<bool> stop_{false};
    PtyPair pty_;
    // Read before the worker starts, so a driver that parks the line at once cannot slip past the first look.
    bool parked_ = line_parked(pty_.master_fd());  // the worker's only
    std::atomic<bool> in_reset_{!parked_};
    std::thread worker_;
};

}  // namespace alpacacore::test
