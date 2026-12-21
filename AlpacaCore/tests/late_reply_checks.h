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

// The NexStar hand-controller wrappers (SynScan and Celestron) after a late or repeated reply (issue #3710), checked
// the same way for both and over both transports. Replies carry no command name, so a stale one answers the next
// command unless the wrapper drops it.

#include <termios.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "catch2_compat.h"
#include "driver_rig.h"
#include "fake_mount_server.h"
#include "pty_responder.h"

namespace alpacacore::test {

/// A wrapper (the process-wide singleton) connected to a scripted hand controller, over TCP or a pty.
template <typename Wrapper, typename Info, typename Type>
class LateReplyRig {
public:
    explicit LateReplyRig(bool serial, int timeout_ms = 150) {
        const auto responder = [this](const std::string& chunk) { return answer(chunk); };
        Info info;
        info.response_timeout_ms = timeout_ms;
        if (serial) {
            pty_ = std::make_unique<PtyResponder>(responder);
            info.type = Type::Serial;
            info.port_path = pty_->slave_path();
        } else {
            server_ = std::make_unique<FakeMountServer>(responder);
            REQUIRE(server_->ok());
            info.type = Type::Network;
            info.host = "127.0.0.1";
            info.tcp_port = server_->port();
        }
        REQUIRE(wrapper().connect(info));
    }
    ~LateReplyRig() {
        if (pty_) block_writes(false);
        wrapper().disconnect();
    }
    LateReplyRig(const LateReplyRig&) = delete;
    LateReplyRig& operator=(const LateReplyRig&) = delete;

    static Wrapper& wrapper() { return Wrapper::instance(); }

    /// The next `command` is answered only after its timeout: its reply comes in front of the next non-stop one's.
    void answer_late(char command) {
        std::lock_guard<std::mutex> lock(mutex_);
        late_command_ = command;
    }
    /// The next `command` gets its reply twice.
    void answer_twice(char command) {
        std::lock_guard<std::mutex> lock(mutex_);
        twice_command_ = command;
    }
    /// Nothing is answered until this is called with false; the replies owed then come in front of the next one.
    void set_silent(bool silent) {
        std::lock_guard<std::mutex> lock(mutex_);
        silent_ = silent;
    }
    /// Serial only: the line takes no more bytes, so a write times out with the link still there.
    void block_writes(bool blocked) { (void)::tcflow(pty_->keepalive_fd(), blocked ? TCOOFF : TCOON); }
    /// Bytes the hand controller sends unprompted.
    void push(const std::string& bytes) {
        if (pty_) {
            pty_->push(bytes);
        } else {
            server_->push(bytes);
        }
    }
    /// The cable is pulled (serial) or the adapter resets the connection (TCP): the next write fails.
    void pull_link() {
        if (pty_) {
            pty_->unplug();
        } else {
            server_->reset_connections();
        }
    }
    /// Each echo is answered `delay` after it came (real time, as the wrapper's reply reads are).
    void delay_echoes(std::chrono::milliseconds delay) { echo_delay_ms_.store(static_cast<int>(delay.count())); }
    /// The next `command` gets its reply without the '#', which follows `delay` later.
    void delay_terminator(char command, std::chrono::milliseconds delay) {
        std::lock_guard<std::mutex> lock(mutex_);
        late_terminator_command_ = command;
        terminator_delay_ = delay;
    }
    /// The byte of each echo received so far.
    std::string echo_bytes() {
        std::lock_guard<std::mutex> lock(mutex_);
        return echo_bytes_;
    }
    /// The first byte of each command received since the last call.
    std::string take_commands() {
        std::lock_guard<std::mutex> lock(mutex_);
        return std::exchange(commands_, {});
    }

    std::string commands() {
        std::lock_guard<std::mutex> lock(mutex_);
        return commands_;
    }

private:
    static std::string reply_to(const std::string& chunk) {
        switch (chunk.empty() ? '\0' : chunk[0]) {
            case 'K':
                return chunk.substr(1, 1) + "#";
            case 'e':
                return "12AB0500,20000500#";
            case 't':
                return "\x02#";
            case 'L':
                return "0#";
            default:
                return "#";  // M and the P moves
        }
    }

    std::string answer(const std::string& chunk) {
        const char command = chunk.empty() ? '\0' : chunk[0];
        if (command == 'K') std::this_thread::sleep_for(std::chrono::milliseconds(echo_delay_ms_.load()));
        std::unique_lock<std::mutex> lock(mutex_);
        commands_ += command;
        if (command == 'K' && chunk.size() > 1) echo_bytes_ += chunk[1];
        const std::string reply = reply_to(chunk);
        if (command == late_terminator_command_) {
            late_terminator_command_ = '\0';
            const auto delay = terminator_delay_;
            lock.unlock();
            push(reply.substr(0, reply.size() - 1));
            std::this_thread::sleep_for(delay);
            return "#";
        }
        if (silent_ || command == late_command_) {
            late_command_ = '\0';
            owed_ += reply;
            return {};
        }
        if (command == twice_command_) {
            twice_command_ = '\0';
            return reply + reply;
        }
        if (command == 'M' || command == 'P') return reply;
        return std::exchange(owed_, {}) + reply;
    }

    std::mutex mutex_;
    std::string commands_;
    std::string owed_;
    char late_command_ = '\0';
    char twice_command_ = '\0';
    char late_terminator_command_ = '\0';
    std::chrono::milliseconds terminator_delay_{0};
    std::string echo_bytes_;
    std::atomic<int> echo_delay_ms_{0};
    bool silent_ = false;
    std::unique_ptr<FakeMountServer> server_;
    std::unique_ptr<PtyResponder> pty_;
};

/// A reply that comes after its command timed out answers no later command, and costs one echo.
template <typename Rig>
void check_late_reply_is_skipped(bool serial) {
    Rig rig(serial);
    rig.answer_late('e');
    CHECK_THROWS(rig.wrapper().get_ra_dec_raw(true));
    CHECK(rig.wrapper().get_tracking_mode() == 2);
    CHECK_FALSE(rig.wrapper().is_goto_in_progress());
    CHECK(rig.take_commands() == "eKtL");
}

/// A reply the hand controller sends twice answers no later command, with no extra exchange.
template <typename Rig>
void check_repeated_reply_is_dropped(bool serial) {
    Rig rig(serial);
    rig.answer_twice('e');
    CHECK(rig.wrapper().get_ra_dec_raw(true).first == 0x12AB05);
    CHECK(rig.wrapper().get_tracking_mode() == 2);
    CHECK(rig.take_commands() == "et");
}

/// The stops go out before the echo that follows a timeout, and the next other command still sends that echo.
template <typename Rig>
void check_stops_go_before_the_echo(bool serial) {
    Rig rig(serial);
    rig.answer_late('e');
    CHECK_THROWS(rig.wrapper().get_ra_dec_raw(true));
    rig.wrapper().cancel_goto();
    rig.wrapper().move_axis_fixed_rate(1, 0);
    rig.wrapper().move_axis_variable_rate(0, 0.0);
    const std::string stops = rig.take_commands();
    CHECK(stops.substr(0, 4) == "eMPP");
    CHECK(stops.find('K') == std::string::npos);
    CHECK(rig.wrapper().get_tracking_mode() == 2);
    CHECK(rig.take_commands() == "Kt");
}

/// A hand controller that stays silent fails each command as before, after one timeout, and the first answer after
/// that ends it: the echoes it still owes answer nothing.
template <typename Rig>
void check_silence_fails_as_before(bool serial, const std::string& timeout_text) {
    Rig rig(serial);
    rig.set_silent(true);
    for (int i = 0; i < 3; ++i) {
        std::string message;
        const auto took = timed([&] {
            CHECK(error_code_of([&] { (void)rig.wrapper().get_tracking_mode(); }, &message) ==
                  AlpacaError::DriverException);
        });
        CHECK(message == timeout_text);
        CHECK(took < std::chrono::milliseconds(600));  // 150 ms and the 200 ms read slice: one timeout, not two
    }
    CHECK(rig.take_commands() == "tKK");
    rig.set_silent(false);
    CHECK(rig.wrapper().get_tracking_mode() == 2);
    CHECK_FALSE(rig.wrapper().is_goto_in_progress());
    CHECK(rig.take_commands() == "KtL");
}

/// An echo that cannot be written fails the command that needed it and keeps the link; the next command echoes again.
template <typename Rig>
void check_unsent_echo_keeps_the_link(const std::string& write_text) {
    Rig rig(/*serial=*/true);
    rig.answer_late('e');
    CHECK_THROWS(rig.wrapper().get_ra_dec_raw(true));
    rig.block_writes(true);
    std::string message;
    CHECK(error_code_of([&] { (void)rig.wrapper().get_tracking_mode(); }, &message) == AlpacaError::DriverException);
    CHECK(message == write_text);
    CHECK(rig.wrapper().is_connected());
    rig.block_writes(false);
    CHECK(rig.wrapper().get_tracking_mode() == 2);
    CHECK(rig.take_commands() == "eKt");
}

/// An echo whose time is already up (under 1 ms left) fails the command with the timeout, and the command is not sent.
template <typename Rig>
void check_spent_echo_time_is_a_timeout(bool serial, const std::string& timeout_text) {
    Rig rig(serial, /*timeout_ms=*/1);
    rig.set_silent(true);
    CHECK_THROWS(rig.wrapper().get_tracking_mode());
    std::string message;
    CHECK(error_code_of([&] { (void)rig.wrapper().get_tracking_mode(); }, &message) == AlpacaError::DriverException);
    CHECK(message == timeout_text);
    CHECK(wait_until([&] { return rig.commands().size() >= 2; }, std::chrono::seconds(2)));
    CHECK(rig.take_commands() == "tK");
}

/// Every echo takes a new byte from g to z (z wraps to g): no hex digit, so no position or status reply that comes
/// late can end with it.
template <typename Rig>
void check_each_echo_takes_a_new_byte(bool serial) {
    Rig rig(serial);
    for (int i = 0; i < 3; ++i) {
        rig.answer_late('e');
        CHECK_THROWS(rig.wrapper().get_ra_dec_raw(true));
        CHECK(rig.wrapper().get_tracking_mode() == 2);
    }
    const std::string bytes = rig.echo_bytes();
    REQUIRE(bytes.size() == 3);
    for (std::size_t i = 0; i < bytes.size(); ++i) {
        CHECK(bytes[i] >= 'g');
        CHECK(bytes[i] <= 'z');
        if (i > 0) CHECK(bytes[i] == (bytes[i - 1] == 'z' ? 'g' : static_cast<char>(bytes[i - 1] + 1)));
    }
}

/// The echo check gives up at the command's timeout even while stale replies keep coming, none of them the echo.
template <typename Rig>
void check_echo_gives_up_at_its_timeout_while_replies_come(bool serial, const std::string& timeout_text) {
    Rig rig(serial);
    rig.answer_late('e');
    CHECK_THROWS(rig.wrapper().get_ra_dec_raw(true));
    rig.set_silent(true);
    std::atomic<bool> stop{false};
    std::thread chatter([&] {
        const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(3);
        while (!stop.load() && std::chrono::steady_clock::now() < until) {
            rig.push("#");  // an empty reply, which the echo check reads past
            // Real time: the wrapper's reply reads keep a steady_clock deadline, and this stays inside a read slice.
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    });
    std::string message;
    const auto took = timed([&] {
        CHECK(error_code_of([&] { (void)rig.wrapper().get_tracking_mode(); }, &message) ==
              AlpacaError::DriverException);
    });
    stop.store(true);
    chatter.join();
    CHECK(message == timeout_text);
    CHECK(took < std::chrono::milliseconds(1500));  // 150 ms and a read slice, never the 3 s of chatter
    CHECK(rig.take_commands() == "eK");
}

/// An echo that takes longer than one read slice is still waited for, up to the command's own timeout.
template <typename Rig>
void check_slow_echo_is_waited_for(bool serial) {
    Rig rig(serial, /*timeout_ms=*/1000);
    rig.answer_late('e');
    CHECK_THROWS(rig.wrapper().get_ra_dec_raw(true));
    rig.delay_echoes(std::chrono::milliseconds(500));
    CHECK(rig.wrapper().get_tracking_mode() == 2);
    CHECK(rig.take_commands() == "eKt");
}

/// A binary reply's '#' that comes after its payload is read with it, so it answers no later command.
template <typename Rig>
void check_late_binary_terminator_answers_no_later_command(bool serial) {
    Rig rig(serial);
    rig.delay_terminator('t', std::chrono::milliseconds(50));
    CHECK(rig.wrapper().get_tracking_mode() == 2);
    CHECK(rig.wrapper().get_ra_dec_raw(true).first == 0x12AB05);
    CHECK(rig.take_commands() == "te");
}

/// An echo whose write finds the link gone loses the link: NotConnected, and the wrapper reports it dead.
template <typename Rig>
void check_echo_on_a_gone_link_loses_it(bool serial) {
    Rig rig(serial);
    rig.answer_late('e');
    CHECK_THROWS(rig.wrapper().get_ra_dec_raw(true));
    rig.pull_link();
    CHECK(error_code_of([&] { (void)rig.wrapper().get_tracking_mode(); }) == AlpacaError::NotConnected);
    CHECK_FALSE(rig.wrapper().link_alive());
}

}  // namespace alpacacore::test
