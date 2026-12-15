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

// The link session of a WandererAstro device that streams its status unprompted: the cover, the SFW filter wheel and
// the WandererBox (issue #2690). It owns the serial link, the connect handshake, the reader thread, the silence latch,
// link loss and its reason, teardown and the command write. Each protocol wrapper keeps its frame parser, its ready
// condition, its command codes and its own refusals, and hands them in as functions (decision 0013: compose, no base
// class).

#pragma once

#include <alpacacore/util/link_health.h>
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/task_clock.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace alpacacore::vendor::wandererastro::detail {

/// What one streamed-status device tells its session. The functions marked "state lock" run under the session's
/// state lock, the lock the wrapper's getters take through StreamSession::lock_state().
struct StreamDevice {
    std::string name;        // "WandererCover": exceptions and the link-lost log line
    std::string log_name;    // "Filter wheel": the fault and restore log lines
    std::string unit;        // "cover": "Connect again once the cover is back"
    std::string fault_note;  // after "cached status is invalid" in the fault log line, e.g. " and reads will fail"
    std::string serial_owner;
    std::string model_prefix;  // starts this device's own model token; another product's names a stale port
    char terminator = '\n';    // ends every command
    /// State lock: publish what the connect's feed parsed; true when a frame (or a field of one) landed.
    std::function<bool()> land;
    /// State lock: drop the cached status, the firmware date and any per-session state.
    std::function<void()> clear;
    /// State lock: mark the cached status invalid while the link is faulted.
    std::function<void()> invalidate;
    /// State lock: how much silence latches the fault.
    std::function<std::chrono::milliseconds()> silence_limit;
};

class StreamSession {
public:
    enum class Handshake : std::uint8_t { Ready, HungUp, TimedOut };

    StreamSession(util::TaskClock& clock, StreamDevice device);
    ~StreamSession();

    StreamSession(const StreamSession&) = delete;
    StreamSession& operator=(const StreamSession&) = delete;

    /// Opens @p port and reads frames on the caller's thread until @p ready (state lock) holds after a landing, the
    /// port hangs up, or @p timeout_ms passes. No lock is held across a read (decision 0016). @p feed parses one byte
    /// with no lock held and returns true when it has something to land; it is the connection's parser, used by the
    /// reader too, so a partial frame carries over. Anything but Ready clears the cache, closes the port and keeps no
    /// loss reason: a session that never started is not lost (decision 0009 rule 4). Throws InvalidOperation while
    /// connected, NotConnected when the port does not open, and util::StaleEndpoint when the port streams the
    /// complete model token of another WandererAstro product (issue #3605).
    Handshake handshake(const std::string& port, int timeout_ms, std::function<bool(char)> feed,
                        const std::function<bool()>& ready);
    /// After Ready: publishes the session and starts the reader.
    void publish();
    /// Stops the reader, clears the cache and the loss reason, and closes the port. Also undoes a Ready handshake
    /// the wrapper refuses.
    void disconnect();

    bool is_connected() const;
    bool link_alive() const { return !link_lost_.load(); }
    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at() { return link_lost_at_.consume(); }
    std::optional<std::string> link_fault() const;
    std::unique_lock<std::mutex> lock_state() const { return std::unique_lock<std::mutex>(state_mutex_); }

    /// Writes @p code and the device's terminator. NotConnected before a publish or on a lost link; a write that
    /// meets a hangup loses the link (decision 0009 point 2(a)); any other failure is a DriverException.
    void send(const std::string& code);

    /// Test seam: runs with each byte read, handshake and reader alike, before anything else sees it, no lock held.
    void set_byte_hook(std::function<void(char)> hook) { byte_hook_ = std::move(hook); }
    /// Test seam: runs on the reader with each byte the feed reports, before it lands, no lock held.
    void set_frame_hook(std::function<void()> hook) { frame_hook_ = std::move(hook); }

private:
    struct Pass {
        bool landed = false;
        std::optional<std::string> ended;  // a hangup or a stale fault: the reason
    };

    Pass read_pass(bool on_reader, int window_ms);
    void note_product(char ch);
    std::optional<std::string> check_link_silence(int fd);
    void reader_loop();
    void end_link_from_reader(const std::string& reason);
    void lose_link_locked(const std::string& reason);
    void stop_reader();

    util::TaskClock& clock_;  // link health and the loss stamp only (issue #730); outlives the session
    const StreamDevice device_;

    mutable std::mutex io_mutex_;     // serial_link_, connected_, port_; taken before state_mutex_
    mutable std::mutex state_mutex_;  // health_, loss_reason_ and the wrapper's cache
    util::SerialLink serial_link_;
    std::string port_;
    bool connected_ = false;

    util::StreamLinkHealth health_;  // issue #237
    // Decision 0009 (issue #1988): the reason for link_fault(); link_lost_ is the lock-free latch link_alive() reads.
    // Both are cleared by the next handshake() or disconnect().
    std::string loss_reason_;
    std::atomic<bool> link_lost_{false};
    util::LinkLostStamp link_lost_at_;  // decision 0009 rule 3; consumed by the next handshake()

    // The handshake's thread only: the token being read, and the model token of another product once one is complete.
    std::string product_token_;
    std::string other_product_;

    std::function<bool(char)> feed_;  // the connection's parser: the handshake's thread, then the reader's
    std::atomic<bool> running_{false};
    std::thread reader_thread_;
    std::function<void(char)> byte_hook_;
    std::function<void()> frame_hook_;
};

}  // namespace alpacacore::vendor::wandererastro::detail
