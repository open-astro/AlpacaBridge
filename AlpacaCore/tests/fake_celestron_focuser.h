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

#include <alpacacore/vendor/celestron/celestron_cgx_protocol.h>
#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "fake_pty_write.h"

namespace alpacacore::test {

// Celestron Focus Motor on its own USB port (issue #896): AUX device 0x12
// answering the commands the reporter's script and INDI's driver use.
// Calibration: 0x2A 01 starts it, 0x2A 00 aborts it and, as the reporter saw
// on hardware (issue #896), wipes the limits even when no calibration runs;
// 0x2B answers [complete, state] (INDI's layout). A GOTO is explicit by default
// (complete_move()); set_travel_rate() makes it travel to the target over time
// instead, computed from steady_clock when the motor is asked (no thread), and
// a 0x24 abort stops it where it is. KNOWN PARITY GAPS: calibration is
// explicit (complete_calibration()), not timed; the encoder does not sweep
// during a calibration; the travel rate is a stand-in, not a measured 94155
// speed; replies to commands the fake does not know are silent, as on the bus.
class FakeCelestronFocuser {
public:
    FakeCelestronFocuser() : pty_("FakeCelestronFocuser"), worker_([this] { run(); }) {}
    ~FakeCelestronFocuser() {
        stop_.store(true);
        if (worker_.joinable()) worker_.join();
    }

    FakeCelestronFocuser(const FakeCelestronFocuser&) = delete;
    FakeCelestronFocuser& operator=(const FakeCelestronFocuser&) = delete;

    bool ok() const { return pty_.master_fd() >= 0; }
    std::string slave_path() const { return pty_.slave_path(); }
    // A USB unplug: the worker stops (a held gate included) and the pty master closes, so the driver's poll sees a
    // hangup and its reads end at once from here on (PtyPair::sever()). Not reversible.
    void sever_link() {
        stop_.store(true);
        gate_cv_.notify_all();
        if (worker_.joinable()) worker_.join();
        pty_.sever();
    }

    void set_limits(std::uint32_t low, std::uint32_t high) {
        std::lock_guard<std::mutex> lock(mutex_);
        low_ = low;
        high_ = high;
    }
    void set_raw_position(std::uint32_t raw) {
        std::lock_guard<std::mutex> lock(mutex_);
        raw_ = raw;
    }
    void set_version(std::vector<std::uint8_t> version) {
        std::lock_guard<std::mutex> lock(mutex_);
        version_ = std::move(version);
    }
    void set_muted(bool muted) { muted_.store(muted); }
    // The next `times` requests with this command get no reply (lost frames).
    void drop_next_reply(std::uint8_t command, int times = 1) {
        std::lock_guard<std::mutex> lock(mutex_);
        drop_next_ = command;
        drop_times_ = times;
    }

    // The next reply to this command goes out with a wrong checksum.
    void corrupt_next_reply(std::uint8_t command) {
        std::lock_guard<std::mutex> lock(mutex_);
        corrupt_next_ = command;
    }

    // Shorten the next emitted payload for this command while keeping its AUX frame valid.
    void truncate_next_reply(std::uint8_t command, std::size_t size) {
        std::lock_guard<std::mutex> lock(mutex_);
        truncation_.emplace(command, size);
    }

    // Opt-in: a GOTO travels at this many encoder counts per second instead of waiting for complete_move(). 0 (the
    // default) keeps the explicit mode.
    // TODO: replace the stand-in rates callers pass with the measured 94155 focus-motor speed.
    void set_travel_rate(std::uint32_t counts_per_second) {
        std::lock_guard<std::mutex> lock(mutex_);
        advance_locked();
        travel_rate_ = counts_per_second;
    }

    // One-shot: the GOTO completes just after the next 0x01 position reply is composed, so that reply carries the
    // position from before the arrival and every later reply (0x13 included) sees the motor stopped at the target.
    void complete_move_after_position_reply() {
        std::lock_guard<std::mutex> lock(mutex_);
        complete_after_position_ = true;
    }

    // Finishes the motion a GOTO started: the encoder reaches the target.
    void complete_move() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (target_) raw_ = *target_;
        target_.reset();
    }

    // Finishes a running calibration with these limits.
    void complete_calibration(std::uint32_t low, std::uint32_t high) {
        std::lock_guard<std::mutex> lock(mutex_);
        low_ = low;
        high_ = high;
        calibrating_ = false;
        calibration_complete_ = true;
    }
    // While held, 0x2B reports [0, 0] (idle) even during a calibration: a
    // motor whose status has not caught up with the start yet.
    void hold_calibration_status_idle(bool hold) {
        std::lock_guard<std::mutex> lock(mutex_);
        status_idle_held_ = hold;
    }
    bool calibrating() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return calibrating_;
    }

    // One-shot: the next request with this command is held, unanswered and
    // unrecorded, until release_gate(), so a test can act while the driver
    // waits on that reply. wait_gate_reached() reports when it arrived.
    void gate_next(std::uint8_t command) {
        std::lock_guard<std::mutex> lock(gate_mutex_);
        gate_command_ = command;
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

    std::uint32_t raw_position() const {
        std::lock_guard<std::mutex> lock(mutex_);
        advance_locked();
        return raw_;
    }
    bool moving() const {
        std::lock_guard<std::mutex> lock(mutex_);
        advance_locked();
        return target_.has_value();
    }
    std::optional<std::uint32_t> last_goto() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return last_goto_;
    }
    int count(std::uint8_t command) const {
        std::lock_guard<std::mutex> lock(mutex_);
        return static_cast<int>(std::count_if(requests_.begin(), requests_.end(),
                                              [command](const auto& frame) { return frame.command == command; }));
    }
    std::vector<alpacacore::vendor::celestron::AuxFrame> requests() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return requests_;
    }

private:
    void run() {
        std::vector<std::uint8_t> buffer;
        while (!stop_.load()) {
            struct pollfd descriptor {};
            descriptor.fd = pty_.master_fd();
            descriptor.events = POLLIN;
            if (::poll(&descriptor, 1, 20) <= 0 || (descriptor.revents & POLLIN) == 0) continue;
            std::uint8_t bytes[128];
            const ssize_t count = ::read(pty_.master_fd(), bytes, sizeof(bytes));
            if (count <= 0) continue;
            buffer.insert(buffer.end(), bytes, bytes + count);
            process(buffer);
        }
    }

    void process(std::vector<std::uint8_t>& buffer) {
        using alpacacore::vendor::celestron::AuxFrame;
        using alpacacore::vendor::celestron::decode_aux_frame;
        using alpacacore::vendor::celestron::encode_aux_frame;
        while (!buffer.empty()) {
            buffer.erase(buffer.begin(), std::find(buffer.begin(), buffer.end(), 0x3b));
            if (buffer.size() < 2) return;
            const std::size_t size = static_cast<std::size_t>(buffer[1]) + 3;
            if (size < 6 || size > 32) {
                buffer.erase(buffer.begin());
                continue;
            }
            if (buffer.size() < size) return;
            AuxFrame request;
            try {
                request = decode_aux_frame(std::span<const std::uint8_t>(buffer.data(), size));
            } catch (const std::invalid_argument&) {
                buffer.erase(buffer.begin());
                continue;
            }
            buffer.erase(buffer.begin(), buffer.begin() + static_cast<std::ptrdiff_t>(size));
            if (request.destination != 0x12) continue;
            hold_at_gate(request.command);
            auto payload = respond(request);
            if (!payload || muted_.load() || take_drop(request.command)) continue;
            truncate_if_requested(request.command, *payload);
            auto bytes = encode_aux_frame(AuxFrame{
                .source = 0x12, .destination = request.source, .command = request.command, .payload = *payload});
            corrupt_if_requested(request.command, bytes);
            static_cast<void>(
                pty_write_bounded(pty_.master_fd(), reinterpret_cast<const char*>(bytes.data()), bytes.size(), stop_));
        }
    }

    // Bounded by stop_, so a test that never releases cannot hang the destructor.
    void hold_at_gate(std::uint8_t command) {
        std::unique_lock<std::mutex> lock(gate_mutex_);
        if (gate_command_ != command) return;
        gate_command_.reset();
        gate_reached_ = true;
        gate_cv_.notify_all();
        while (!gate_open_ && !stop_.load()) gate_cv_.wait_for(lock, std::chrono::milliseconds(20));
    }

    bool take_drop(std::uint8_t command) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (drop_next_ != command) return false;
        if (--drop_times_ <= 0) drop_next_.reset();
        return true;
    }

    void truncate_if_requested(std::uint8_t command, std::vector<std::uint8_t>& payload) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!truncation_ || truncation_->first != command) return;
        payload.resize(std::min(payload.size(), truncation_->second));
        truncation_.reset();
    }

    void corrupt_if_requested(std::uint8_t command, std::vector<std::uint8_t>& bytes) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (corrupt_next_ != command) return;
        bytes.back() ^= 0xff;
        corrupt_next_.reset();
    }

    static void put_be(std::vector<std::uint8_t>& out, std::uint32_t value, int bytes) {
        for (int shift = (bytes - 1) * 8; shift >= 0; shift -= 8)
            out.push_back(static_cast<std::uint8_t>(value >> shift));
    }

    // Moves the encoder along the GOTO for the time since the last look. Caller holds mutex_.
    void advance_locked() const {
        const auto now = std::chrono::steady_clock::now();
        if (target_ && travel_rate_ > 0) {
            const double travelled =
                std::chrono::duration<double>(now - travel_stamp_).count() * static_cast<double>(travel_rate_);
            const double remaining = std::abs(static_cast<double>(*target_) - static_cast<double>(raw_));
            if (travelled >= remaining) {
                raw_ = *target_;
                target_.reset();
            } else {
                const auto step = static_cast<std::uint32_t>(travelled);
                if (step == 0) return;  // keep the stamp so a fast poll does not lose the fraction of a count
                raw_ = *target_ > raw_ ? raw_ + step : raw_ - step;
            }
        }
        travel_stamp_ = now;
    }

    std::optional<std::vector<std::uint8_t>> respond(const alpacacore::vendor::celestron::AuxFrame& request) {
        std::lock_guard<std::mutex> lock(mutex_);
        advance_locked();
        requests_.push_back(request);
        std::vector<std::uint8_t> out;
        switch (request.command) {
            case 0x01:
                put_be(out, raw_, 3);
                if (complete_after_position_) {
                    complete_after_position_ = false;
                    if (target_) raw_ = *target_;
                    target_.reset();
                }
                return out;
            case 0x02:
                if (request.payload.size() != 3) return std::nullopt;
                target_ = (static_cast<std::uint32_t>(request.payload[0]) << 16) |
                          (static_cast<std::uint32_t>(request.payload[1]) << 8) | request.payload[2];
                last_goto_ = target_;
                return out;
            case 0x13:
                out.push_back(target_ ? 0x00 : 0xff);
                return out;
            case 0x24:
                if (request.payload.size() == 1 && request.payload[0] == 0) target_.reset();
                return out;
            case 0x2a:
                if (request.payload.size() != 1) return std::nullopt;
                if (request.payload[0] == 1) {
                    calibrating_ = true;
                    calibration_complete_ = false;
                } else {
                    calibrating_ = false;
                    calibration_complete_ = false;
                    low_ = 0;
                    high_ = 0;
                }
                return out;
            case 0x2b:
                if (status_idle_held_) {
                    out = {0x00, 0x00};
                } else {
                    out.push_back(calibration_complete_ ? 0x01 : 0x00);
                    out.push_back(calibrating_ ? 0x05 : 0x00);
                }
                return out;
            case 0x2c:
                put_be(out, low_, 4);
                put_be(out, high_, 4);
                return out;
            case 0xfe:
                return version_;
            default:
                return std::nullopt;
        }
    }

    mutable std::mutex mutex_;
    std::uint32_t low_ = 1000;
    std::uint32_t high_ = 61000;
    mutable std::uint32_t raw_ = 30000;
    mutable std::optional<std::uint32_t> target_;
    std::uint32_t travel_rate_ = 0;
    mutable std::chrono::steady_clock::time_point travel_stamp_ = std::chrono::steady_clock::now();
    std::optional<std::uint32_t> last_goto_;
    std::optional<std::uint8_t> drop_next_;
    std::optional<std::uint8_t> corrupt_next_;
    int drop_times_ = 0;
    std::optional<std::pair<std::uint8_t, std::size_t>> truncation_;
    bool calibrating_ = false;
    bool calibration_complete_ = false;
    bool status_idle_held_ = false;
    bool complete_after_position_ = false;
    std::vector<std::uint8_t> version_{7, 11, 0x0b, 0xb8};
    std::vector<alpacacore::vendor::celestron::AuxFrame> requests_;
    std::mutex gate_mutex_;
    std::condition_variable gate_cv_;
    std::optional<std::uint8_t> gate_command_;
    bool gate_reached_ = false;
    bool gate_open_ = false;
    std::atomic<bool> muted_{false};
    std::atomic<bool> stop_{false};
    PtyPair pty_;
    std::thread worker_;
};

}  // namespace alpacacore::test
