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

// Hardware-free QHY Q-Focuser firmware behind a pseudo-terminal. The driver
// opens the pty slave exactly like the focuser's GD32 CDC-ACM port; this
// fake answers on the master with the JSON request/response pairs the
// protocol wrapper sends (replies copied from a real unit, firmware
// 20231207):
//
//   {"cmd_id":1}            -> {"idx":1,"id":"...","version":20231207,"bv":208}
//   {"cmd_id":5}            -> {"idx":5,"pos":<position>}
//   {"cmd_id":4}            -> {"idx":4,"temp":..,"c_t":..,"c_r":..,"o_t":..,"sg":0}
//   {"cmd_id":6,"tar":N}    -> {"idx":6}   (position steps toward N on each poll)
//   {"cmd_id":3}            -> {"idx":3}   (stops at the current position)
//   7 / 12 / 13 / 16        -> {"idx":<same>}
//
// Motion is simulated as `steps_per_poll` steps per position query, so a
// test can watch IsMoving flip without real time passing.

#include <poll.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "connect_hold_gate.h"
#include "fake_pty_write.h"

namespace alpacacore::test {

class FakeQhyQFocuser {
public:
    FakeQhyQFocuser() : pty_("FakeQhyQFocuser") {
        reader_ = std::thread([this] { run(); });
    }

    ~FakeQhyQFocuser() {
        stop_.store(true);
        if (reader_.joinable()) reader_.join();
    }

    FakeQhyQFocuser(const FakeQhyQFocuser&) = delete;
    FakeQhyQFocuser& operator=(const FakeQhyQFocuser&) = delete;

    std::string slave_path() const { return pty_.slave_path(); }
    /// The pty's keep-alive slave fd: lets a test read or retune the line the
    /// driver holds without opening the slave path, which TIOCEXCL refuses
    /// while the driver is connected (#1202).
    int keepalive_fd() const { return pty_.keepalive_fd(); }

    /// Close the pty master now, so the driver's next read sees the port vanish
    /// (POLLHUP / EOF / EIO) exactly like a mid-session USB unplug. Used to test
    /// that transact_locked() fails fast instead of busy-spinning to timeout.
    void sever() { pty_.sever(); }

    /// Every command received so far, in wire order.
    std::vector<std::string> commands() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return commands_;
    }

    /// Every command and every newline kick received so far, in wire order; a kick is "\n" (#3244: a state-poll
    /// read that gives way to a waiting command sends no kick after the command starts waiting).
    std::vector<std::string> wire() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return wire_;
    }

    /// Number of received commands containing `needle` (e.g. "\"cmd_id\":6").
    int count(const std::string& needle) const {
        std::lock_guard<std::mutex> lock(mutex_);
        int n = 0;
        for (const auto& c : commands_) {
            if (c.find(needle) != std::string::npos) ++n;
        }
        return n;
    }

    /// Handshakes that reached the wire: one per connect.
    int connects() const { return count("\"cmd_id\":1}"); }

    int position() const { return position_.load(); }
    void set_position(int p) { position_.store(p); }
    /// Steps moved toward the target per position poll (0 = a stalled motor).
    void set_steps_per_poll(int n) { steps_per_poll_.store(n); }
    /// Supply voltage reported in c_r (tenths of a volt): 125 = 12.5 V.
    void set_voltage_tenths(int v) { voltage_tenths_.store(v); }
    /// External probe reading in o_t (milli-C): 23881 = 23.881 C.
    void set_external_temperature_milli(int milli_c) { o_t_.store(milli_c); }
    /// Nothing in the probe socket: o_t carries the firmware's sentinel, -111311 on the rig (#2032). The sentinel
    /// floats (-86957 to -111311 seen); set_external_temperature_milli() feeds a particular one.
    void set_external_probe(bool present) { o_t_.store(present ? 23881 : -111311); }
    /// Answer the handshake with a reply that has no "version" field, the shape of a unit that is not a Q-Focuser
    /// (INDI's rule): the connect refuses with that reason after its retries.
    void set_handshake_without_version(bool on) { no_version_.store(on); }
    /// Answer every command except telemetry (cmd_id 4), which is recorded and never answered: the shape
    /// of the real firmware for about 10 s after a move (#2031). The harsher model: position still answers.
    void set_telemetry_muted(bool on) { telemetry_muted_.store(on); }
    /// One shot, then spent: the reply to the next command handled, whichever it is (even an unknown id the fake then
    /// stays silent on) is held for @p delay. A connect waiting on that reply stays open that long; used by the
    /// contract sweep to make Connecting observable.
    void hold_next_reply(std::chrono::milliseconds delay) { hold_ms_.store(static_cast<int>(delay.count())); }
    /// Like hold_next_reply, but the hold waits for the next command with id @p cmd_id (for example 4, the telemetry
    /// the state poll asks for after the position), so a case can park the poll mid-exchange.
    void hold_next_reply_to(int cmd_id, std::chrono::milliseconds delay) {
        hold_id_.store(cmd_id);
        hold_ms_.store(static_cast<int>(delay.count()));
    }

    /// Model the real GD32 firmware's one-reply-behind behaviour: each reply is
    /// held until a later inbound OUT (a command or the driver's newline kick)
    /// clocks it out. With this on, a driver that never kicks gets no reply and
    /// times out. Note a pty has no USB OUT-packet boundary, so this does NOT
    /// reproduce the coalescing that makes tcdrain matter, nor the proactive-
    /// vs-fallback kick timing — those are validated on hardware. Off by
    /// default so the other tests keep deterministic (non-lagged) reads.
    void set_one_behind(bool on) { one_behind_.store(on); }

    /// Answer every command AND every newline kick with an overlong brace-less
    /// blob (longer than the wrapper's kMaxReplyLen, no closing '}'), the shape
    /// of a babbling-but-present tty. The wrapper's reader gives up on such a
    /// reply at once instead of at its slice deadline, which is the path that
    /// used to re-kick in a tight loop (issue #527). kicks() counts the
    /// newlines received so a test can bound the re-kick rate.
    void set_garbage(bool on) { garbage_.store(on); }
    int kicks() const { return kicks_.load(); }

    /// True once the fake has read and acted on every byte the driver wrote: nothing unread on the master and no
    /// batch still being handled. A command's reply goes out from inside its batch, before the newline kick that
    /// follows it is counted, so kicks() and count() are complete only once this holds.
    bool quiescent() const {
        int unread = 0;
        if (ioctl(pty_.master_fd(), FIONREAD, &unread) != 0) return false;
        return unread == 0 && !handling_.load();
    }

    /// Stay silent: every command is recorded and none is answered, the shape
    /// of a hung MCU behind a healthy port. The link stays alive, so the driver
    /// sees timeouts, never a vanished node. Each unanswered exchange costs the
    /// driver its full serial timeout (3 s).
    void set_muted(bool on) { muted_.store(on); }

    /// Answer the connect handshake, the settings telemetry (cmd_id 4) and every
    /// other command except the position poll (cmd_id 5, asked first by
    /// QhyFocuserDriver::probe(), run by util::PolledState::poll_once()): the
    /// shape of a connect whose first state frame is lost.
    void set_state_muted(bool on) { state_muted_.store(on); }

    /// Model the real firmware's corrupt duplicate telemetry frame (#3244; Q-Focuser firmware 20231207, rig
    /// 2026-12-05): once a telemetry reply (cmd_id 4) has gone out, the firmware reads nothing for @p quiet, then
    /// sends a second idx-4 frame that does not parse. Bytes written meanwhile are handled after that frame, and in
    /// one-behind mode they clock nothing out (the firmware was busy when their OUT arrived), so a command's reply
    /// then waits for the next OUT. Zero, the default, turns it off.
    void set_duplicate_telemetry_frame(std::chrono::milliseconds quiet) {
        quiet_ms_.store(static_cast<int>(quiet.count()));
    }
    /// Corrupt duplicate frames sent so far, and when the last one went out (steady clock; the epoch before any).
    int duplicate_frames() const { return duplicate_frames_.load(); }
    std::chrono::steady_clock::time_point last_duplicate_frame_at() const {
        return std::chrono::steady_clock::time_point(std::chrono::nanoseconds(duplicate_frame_at_ns_.load()));
    }

    /// Answer every command with id @p cmd_id with @p text from now on, in place of the firmware's reply: a reply
    /// missing a field, or several objects in one write. An empty @p text leaves that command unanswered.
    void set_reply(int cmd_id, const std::string& text) {
        std::lock_guard<std::mutex> lock(mutex_);
        replies_[cmd_id] = text;
    }

    void send_raw(const std::string& bytes) { pty_write_bounded(pty_.master_fd(), bytes, stop_); }

private:
    // The rig's frame: the reading fields carry INT_MIN/INT_MAX and an unquoted key of raw bytes ends it, so it does
    // not parse and carries no idx the wrapper can read.
    static constexpr const char* kDuplicateTelemetryFrame =
        "{\"idx\":4,\"temp\":2147483648,\"c_t\":-2147483648,\"c_r\":-2147483648,\"o_t\":-2147483648,Q\x01\x02\x03"
        ":0}";

    // Reader thread only. The quiet window after a telemetry reply went out (set_duplicate_telemetry_frame()).
    void start_quiet_window() {
        const int quiet = quiet_ms_.load();
        if (quiet > 0) quiet_until_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(quiet);
    }

    // Reader thread only. The held reply goes out on an OUT (one-behind mode); a fresh telemetry reply going out
    // the first time opens the quiet window.
    void transmit_held() {
        pty_write_bounded(pty_.master_fd(), held_reply_, stop_);
        if (held_is_fresh_telemetry_) {
            held_is_fresh_telemetry_ = false;
            start_quiet_window();
        }
    }

    // Reader thread only. True while the firmware is in its quiet window: the caller reads nothing. At its end the
    // corrupt frame goes out, and the bytes already waiting are handled as having arrived while it was busy.
    bool in_quiet_window() {
        if (!quiet_until_.has_value()) return false;
        const auto now = std::chrono::steady_clock::now();
        if (now < *quiet_until_) {
            std::this_thread::sleep_for(
                std::min<std::chrono::steady_clock::duration>(std::chrono::milliseconds(1), *quiet_until_ - now));
            return true;
        }
        quiet_until_.reset();
        pty_write_bounded(pty_.master_fd(), kDuplicateTelemetryFrame, stop_);
        duplicate_frame_at_ns_.store(
            std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch())
                .count());
        duplicate_frames_.fetch_add(1);
        int unread = 0;
        swallow_outs_ = ioctl(pty_.master_fd(), FIONREAD, &unread) == 0 && unread > 0;
        return false;
    }

    void run() {
        std::string pending;
        char buf[128];
        while (!stop_.load()) {
            if (in_quiet_window()) continue;
            struct pollfd pfd {};
            pfd.fd = pty_.master_fd();
            pfd.events = POLLIN;
            if (poll(&pfd, 1, 20) <= 0) continue;
            // Raised before the read so quiescent() never sees the bytes neither unread nor in hand; lowered once
            // the whole batch is handled.
            handling_.store(true);
            const ssize_t n = read(pty_.master_fd(), buf, sizeof(buf));
            if (n <= 0) {
                handling_.store(false);
                continue;
            }
            for (ssize_t i = 0; i < n; ++i) {
                if (pending.empty() && buf[i] != '{') {
                    if (buf[i] == '\n') {
                        kicks_.fetch_add(1);
                        {
                            std::lock_guard<std::mutex> lock(mutex_);
                            wire_.emplace_back("\n");
                        }
                        if (garbage_.load()) {
                            pty_write_bounded(pty_.master_fd(), std::string(300, '{'), stop_);
                            continue;
                        }
                    }
                    // In one-behind mode a newline "kick" (which the driver
                    // sends after tcdrain-ing the command out) clocks out the
                    // held reply, exactly as the real GD32 firmware does on the
                    // next OUT packet. Outside that mode it is ignored, as
                    // before.
                    if (one_behind_.load() && buf[i] == '\n' && !held_reply_.empty() && !swallow_outs_) {
                        transmit_held();
                    }
                    continue;
                }
                pending += buf[i];
                if (buf[i] == '}') {
                    handle(pending);
                    pending.clear();
                }
            }
            swallow_outs_ = false;  // only the bytes that arrived during a quiet window
            handling_.store(false);
        }
    }

    static int field(const std::string& cmd, const char* key) {
        const std::string k = std::string("\"") + key + "\":";
        const auto at = cmd.find(k);
        if (at == std::string::npos) return -1;
        return std::atoi(cmd.c_str() + at + k.size());
    }

    void handle(const std::string& cmd) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            commands_.push_back(cmd);
            wire_.push_back(cmd);
        }
        if (muted_.load()) return;
        const int id = field(cmd, "cmd_id");
        if (state_muted_.load() && id == 5) return;
        if (telemetry_muted_.load() && id == 4) return;
        std::string reply;
        const int hold_id = hold_id_.load();
        if (hold_id == 0 || hold_id == id) {
            if (const int hold_ms = hold_ms_.exchange(0); hold_ms > 0) {
                hold_id_.store(0);
                alpacacore::test::connect_hold(std::chrono::milliseconds(hold_ms));  // connect_hold_gate.h
            }
        }

        switch (id) {
            case 1:
                reply = no_version_.load()
                            ? "{\"idx\":1,\"id\":\"\\u001f@SL3KG\\u0018TH2C\",\"bv\":208}"
                            : "{\"idx\":1,\"id\":\"\\u001f@SL3KG\\u0018TH2C\",\"version\":20231207,\"bv\":208}";
                break;
            case 5: {
                int pos = position_.load();
                if (moving_.load()) {
                    const int tar = target_.load();
                    const int step = steps_per_poll_.load();
                    if (pos < tar)
                        pos = (tar - pos <= step) ? tar : pos + step;
                    else if (pos > tar)
                        pos = (pos - tar <= step) ? tar : pos - step;
                    position_.store(pos);
                    if (pos == tar) moving_.store(false);
                }
                reply = "{\"idx\":5,\"pos\":" + std::to_string(pos) + "}";
                break;
            }
            case 4:
                reply = "{\"idx\":4,\"temp\":120683,\"c_t\":18727,\"c_r\":" + std::to_string(voltage_tenths_.load()) +
                        ",\"o_t\":" + std::to_string(o_t_.load()) + ",\"sg\":0}";
                break;
            case 6:
                target_.store(field(cmd, "tar"));
                moving_.store(true);
                reply = "{\"idx\":6}";
                break;
            case 3:
                moving_.store(false);
                reply = "{\"idx\":3}";
                break;
            case 7:
            case 12:
            case 13:
            case 16:
                reply = "{\"idx\":" + std::to_string(id) + "}";
                break;
            default:
                return;  // unknown command: the firmware stays silent
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (const auto it = replies_.find(id); it != replies_.end()) reply = it->second;
        }
        if (reply.empty()) return;  // set_reply(id, ""): silent
        if (garbage_.load()) {
            pty_write_bounded(pty_.master_fd(), std::string(300, '{'), stop_);
            return;
        }
        if (one_behind_.load()) {
            // Model the real firmware: this command's OUT transmits the
            // PREVIOUS reply, and the freshly computed one is held until the
            // next OUT (a later command, or the driver's newline kick above).
            // A driver that writes a command and reads without kicking sees
            // only the stale reply and never this one -- which is the failure
            // the driver's tcdrain+kick sequence exists to fix, so a test in
            // this mode fails if that sequence is removed.
            if (!held_reply_.empty() && !swallow_outs_) transmit_held();
            held_reply_ = reply;
            held_is_fresh_telemetry_ = id == 4;
            return;
        }
        pty_write_bounded(pty_.master_fd(), reply, stop_);
        if (id == 4) start_quiet_window();
    }

    PtyPair pty_;
    std::thread reader_;
    std::atomic<bool> stop_{false};
    std::atomic<int> hold_ms_{0};
    std::atomic<int> hold_id_{0};  // 0 = hold the next command, whichever it is

    mutable std::mutex mutex_;
    std::vector<std::string> commands_;
    std::vector<std::string> wire_;       // commands and kicks in wire order, guarded by mutex_
    std::map<int, std::string> replies_;  // set_reply(), guarded by mutex_

    std::atomic<int> position_{1000};
    std::atomic<int> target_{1000};
    std::atomic<bool> moving_{false};
    std::atomic<int> steps_per_poll_{100000};  // default: moves complete on the first poll
    std::atomic<int> voltage_tenths_{125};
    std::atomic<int> o_t_{23881};
    std::atomic<bool> telemetry_muted_{false};
    std::atomic<bool> no_version_{false};

    // one_behind_ is set before the driver connects and only read on the
    // reader thread thereafter; held_reply_ is touched solely on that thread
    // (run() and the handle() it calls), so it needs no lock.
    std::atomic<bool> one_behind_{false};
    std::string held_reply_;
    std::atomic<bool> garbage_{false};
    std::atomic<bool> muted_{false};
    std::atomic<bool> state_muted_{false};
    std::atomic<int> kicks_{0};

    // set_duplicate_telemetry_frame(). quiet_until_, held_is_fresh_telemetry_ and swallow_outs_ are reader-thread
    // only, like held_reply_.
    std::atomic<int> quiet_ms_{0};
    std::atomic<int> duplicate_frames_{0};
    std::atomic<std::int64_t> duplicate_frame_at_ns_{0};
    std::optional<std::chrono::steady_clock::time_point> quiet_until_;
    bool held_is_fresh_telemetry_ = false;
    bool swallow_outs_ = false;
    std::atomic<bool> handling_{false};
};

}  // namespace alpacacore::test
