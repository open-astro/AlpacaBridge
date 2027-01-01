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

// A pty-backed device that speaks the Alnitak generic commands, modelled on the ArduinoFlatBox sketch
// (github.com/ivonnyssen/ArduinoFlatBox): it acts on a command once 6 bytes are waiting, reads to the CR, takes the
// second byte as the letter without checking the first, and then drops everything else that is waiting. Its cover state
// is what the sketch remembers, which a restart sets to closed wherever the cover is (physical_angle()).
//
// KNOWN PARITY GAPS
// - A pty has no modem lines: an open does not restart the fake (call reset_board()) and RTS is not seen.
// - The sketch gives up on a line without a CR after 1 s; the fake waits for the CR.
// - The sketch never reports the cover as timed out (3); set_jam() does, for the Optec products that can.
// - Bytes arrive one at a time, as at 9600 baud, except that a whole line drops what follows it in the same write. A
//   real board can keep part of a second command sent early; the fake always loses it.
// - No Optec Flip-Flat, Flat-Man or Dust Cover was compared with it.

#include <poll.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "connect_hold_gate.h"
#include "fake_pty_write.h"

namespace alpacacore::test {

class FakeAlnitakFlatPanel {
public:
    /// @p product 99 has a cover and a light, 98 a cover only, 10, 15 and 19 a light only.
    explicit FakeAlnitakFlatPanel(int product = 99) : pty_("FakeAlnitakFlatPanel"), product_(product) {
        reader_ = std::thread([this] { run(); });
    }

    ~FakeAlnitakFlatPanel() {
        stop_.store(true);
        if (reader_.joinable()) reader_.join();
    }

    FakeAlnitakFlatPanel(const FakeAlnitakFlatPanel&) = delete;
    FakeAlnitakFlatPanel& operator=(const FakeAlnitakFlatPanel&) = delete;

    std::string slave_path() const { return pty_.slave_path(); }

    /// Every command read, without its CR.
    std::vector<std::string> commands() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return commands_;
    }
    int count(const std::string& command) const {
        std::lock_guard<std::mutex> lock(mutex_);
        int n = 0;
        for (const auto& c : commands_) n += c == command ? 1 : 0;
        return n;
    }

    void clear_commands() {
        std::lock_guard<std::mutex> lock(mutex_);
        commands_.clear();
    }

    /// How long a full cover move takes.
    void set_move_time(std::chrono::milliseconds t) {
        std::lock_guard<std::mutex> lock(mutex_);
        move_time_ = t;
    }
    /// A cover move runs until finish_move(), whatever the time.
    void set_manual_moves(bool manual) {
        std::lock_guard<std::mutex> lock(mutex_);
        manual_ = manual;
    }
    void finish_move() {
        std::lock_guard<std::mutex> lock(mutex_);
        end_move_locked();
    }
    /// The next moves end as @p state: 3 timed out, 0 part-way; -1 restores normal moves.
    void set_jam(int state) {
        std::lock_guard<std::mutex> lock(mutex_);
        jam_ = state;
    }
    /// A move no driver asked for.
    void start_external_move(bool open) {
        std::lock_guard<std::mutex> lock(mutex_);
        start_move_locked(open);
    }

    /// Reads commands and answers none.
    void set_muted(bool muted) { muted_.store(muted); }
    /// Carries out @p letter but sends no reply to it.
    void set_drop_reply(char letter) {
        std::lock_guard<std::mutex> lock(mutex_);
        drop_reply_ = letter;
    }
    /// Sends @p bytes as they are in reply to @p letter; empty restores the reply.
    void set_raw_reply(char letter, const std::string& bytes) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (bytes.empty()) {
            raw_replies_.erase(letter);
        } else {
            raw_replies_[letter] = bytes;
        }
    }
    /// The character in the unused places of a reply: 'O' as Optec and the sketch send, '0' on other devices.
    void set_filler(char filler) { filler_.store(filler); }
    /// The next reply waits @p hold.
    void hold_next_reply(std::chrono::milliseconds hold) { hold_ms_.store(static_cast<int>(hold.count())); }
    /// The port is pulled when @p letter arrives, before its reply.
    void set_unplug_on(char letter) {
        std::lock_guard<std::mutex> lock(mutex_);
        unplug_on_ = letter;
    }
    /// Bytes another program left in the board's buffer.
    void leave_in_buffer(const std::string& bytes) {
        std::lock_guard<std::mutex> lock(mutex_);
        pending_ = bytes;
    }

    /// The boot ends inside the next line: its first @p bytes are lost.
    void cut_next_line(int bytes) {
        std::lock_guard<std::mutex> lock(mutex_);
        cut_ = bytes;
    }

    /// What the board does when an open pulls its reset line: silent for @p boot, and then the light is off, the
    /// level 0 and the cover remembered as closed. Input during the boot is lost.
    void reset_board(std::chrono::milliseconds boot = std::chrono::milliseconds(0)) {
        std::lock_guard<std::mutex> lock(mutex_);
        boot_until_ = std::chrono::steady_clock::now() + boot;
        pending_.clear();
        light_on_ = false;
        brightness_ = 0;
        moving_ = false;
        cover_ = 1;
        remembered_angle_ = 0;
    }

    void set_light(bool on, int brightness) {
        std::lock_guard<std::mutex> lock(mutex_);
        light_on_ = on;
        brightness_ = brightness;
    }
    void set_cover_open() {
        std::lock_guard<std::mutex> lock(mutex_);
        cover_ = 2;
        remembered_angle_ = 90;
        physical_angle_ = 90;
    }

    bool light_on() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return light_on_;
    }
    int brightness() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return brightness_;
    }
    /// Where the cover really is: 0 closed, 90 open, more when it was driven past open.
    int physical_angle() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return physical_angle_;
    }

    /// A USB unplug: the driver's reads and writes fail from here on. Not reversible.
    void unplug() {
        stop_.store(true);
        if (reader_.joinable()) reader_.join();
        pty_.sever();
    }

private:
    void run() {
        char buf[64];
        while (!stop_.load()) {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (moving_ && !manual_ && std::chrono::steady_clock::now() >= move_end_) end_move_locked();
            }
            struct pollfd pfd {};
            pfd.fd = pty_.master_fd();
            pfd.events = POLLIN;
            if (poll(&pfd, 1, 10) <= 0) continue;
            const ssize_t n = read(pty_.master_fd(), buf, sizeof(buf));
            if (n <= 0) continue;
            for (const auto& command : feed(std::string(buf, static_cast<std::size_t>(n)))) {
                if (command.size() >= 2) handle(command);
            }
        }
    }

    // The sketch's loop over @p input: with 6 bytes waiting it reads to the CR and drops the rest of what has arrived.
    std::vector<std::string> feed(const std::string& input) {
        std::vector<std::string> lines;
        std::lock_guard<std::mutex> lock(mutex_);
        if (std::chrono::steady_clock::now() < boot_until_) return lines;
        for (const char c : input) {
            if (cut_ > 0) {
                --cut_;
                continue;
            }
            pending_ += c;
            const auto end = pending_.find('\r');
            if (pending_.size() < 6 || end == std::string::npos) continue;
            const bool whole = end + 1 == pending_.size();
            lines.push_back(pending_.substr(0, end));
            commands_.push_back(lines.back());
            pending_.clear();
            if (whole) break;
        }
        return lines;
    }

    void handle(const std::string& command) {
        const char letter = command[1];
        if (muted_.load()) return;
        if (const int ms = hold_ms_.exchange(0); ms > 0) connect_hold(std::chrono::milliseconds(ms));
        std::string reply;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (letter == unplug_on_) {
                stop_.store(true);  // the reader loop ends; the destructor joins it
                pty_.sever();
                return;
            }
            reply = act_locked(letter, command.substr(2));
            if (letter == drop_reply_) return;
            if (const auto raw = raw_replies_.find(letter); raw != raw_replies_.end()) reply = raw->second;
        }
        pty_write_bounded(pty_.master_fd(), reply, stop_);
    }

    // The sketch's switch: carries the command out and returns its reply, or nothing for an unknown letter.
    std::string act_locked(char letter, const std::string& data) {
        std::string tail(3, filler_.load());
        char digits[8];
        switch (letter) {
            case 'P':
                break;
            case 'O':
            case 'C':
                if (cover_ != (letter == 'O' ? 2 : 1)) start_move_locked(letter == 'O');
                break;
            case 'L':
                light_on_ = true;
                break;
            case 'D':
                light_on_ = false;
                break;
            case 'B':
                brightness_ = std::atoi(data.c_str());
                [[fallthrough]];
            case 'J':
                std::snprintf(digits, sizeof(digits), "%03d", brightness_ % 1000);
                tail = digits;
                break;
            case 'S':
                tail = std::string(moving_ ? "1" : "0") + (light_on_ ? "1" : "0") + std::to_string(cover_);
                break;
            case 'V':
                tail = "003";
                break;
            default:
                return {};
        }
        return std::string("*") + letter + std::to_string(product_) + tail + "\n";
    }

    void start_move_locked(bool open) {
        moving_ = true;
        opening_ = open;
        cover_ = 0;
        move_end_ = std::chrono::steady_clock::now() + move_time_;
    }

    void end_move_locked() {
        if (!moving_) return;
        moving_ = false;
        if (jam_ >= 0) {
            cover_ = jam_;
            return;
        }
        const int target = opening_ ? 90 : 0;
        physical_angle_ += target - remembered_angle_;
        remembered_angle_ = target;
        cover_ = opening_ ? 2 : 1;
    }

    PtyPair pty_;
    const int product_;
    std::thread reader_;
    std::atomic<bool> stop_{false};
    std::atomic<bool> muted_{false};
    std::atomic<char> filler_{'O'};
    std::atomic<int> hold_ms_{0};

    mutable std::mutex mutex_;
    std::vector<std::string> commands_;
    std::string pending_;
    std::map<char, std::string> raw_replies_;
    char drop_reply_ = 0;
    char unplug_on_ = 0;
    std::chrono::steady_clock::time_point boot_until_{};
    std::chrono::milliseconds move_time_{300};
    std::chrono::steady_clock::time_point move_end_{};
    bool manual_ = false;
    int jam_ = -1;
    bool moving_ = false;
    bool opening_ = false;
    bool light_on_ = false;
    int brightness_ = 0;
    int cover_ = 1;  // what the board remembers: 0 neither, 1 closed, 2 open, 3 timed out
    int cut_ = 0;
    int remembered_angle_ = 0;  // where the board thinks the cover is
    int physical_angle_ = 0;
};

}  // namespace alpacacore::test
