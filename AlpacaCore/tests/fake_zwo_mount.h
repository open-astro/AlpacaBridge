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

// Stateful ZWO AM-mount fake for the telescope driver tests (decision 0005,
// decision 0015). It answers the ZWO ":"-command dialect over the loopback
// FakeMountServer, because the driver has no code-level transport seam, and
// derives the mount's motion from the shared FakeTaskClock: a GOTO ends when
// virtual time reaches slew_end, so a test advances the clock instead of
// sleeping. Replies are the ones the driver's wrapper parses
// (zwo_mount_protocol_wrapper.cpp), taken from the wrapper, not from memory.
// A command the wrapper sends blind (send_command_blind: ":Q", ":TQ"/":TL"/":TS",
// ":Rv", ":Rg", ":Mg", jogs, ":hP", ":hC") gets no reply, as on the wire; a
// stray reply would be read as the next exchange's answer. A command the fake
// does not know gets no reply either, so a test that needs one times out
// visibly instead of reading a guessed value.
//
// Real-time knobs (hold_reply, set_reply_delay, delay_next) model transport latency,
// not a driver timer; they never read the TaskClock.
//
// Two modes. The scripted default (the constructor with a TaskClock) is what the driver cases use. ConformU mode (the
// constructor with a FakeMountMotionModel::Config, #2692) answers from one FakeMountMotionModel on its own clock
// instead: a GOTO moves the reported position over its travel time, ":SMMC" and ":CM" re-label it, tracking follows
// the sky (off, RA drifts east), a jog (":Me" ...) and a guide pulse (":Mg") move their axis, and ":hP" and ":hC"
// reach the park and home positions. The fault knobs (rules, silence, stall, low power, holds and delays) apply in
// both modes; the knobs that script the position (slew duration, land short, hold_running, set_moving, set_position,
// set_tracking, set_park_state, set_second_axis_drift, set_sync_applies, set_alt_az) and the jog and drift
// accessors (jogging, jogging_axes, slewing(), ra_hours(), at_home()...) belong to the scripted mode. ConformU mode
// keeps the harsher AM5 firmware behaviour of the scripted one (":hP" is ignored while tracking is on, open-astro#2097,
// ":MS" below the horizon is refused with e5) and its known gaps: no pointing model (":MS" lands exactly), a GOTO
// leaves the tracking state as it was (no rig evidence of what an AM does at its end), and ":Gps" 3 (park error) and
// the alt-az mode are not modelled.

#include <alpacacore/util/serial_io.h>
#include <alpacacore/util/task_clock.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "fake_mount_motion_model.h"
#include "fake_mount_server.h"

namespace alpacacore::test {

// Fail just the named outgoing mount command at send(2); all other traffic still reaches the real loopback socket.
class FailedZwoSend {
public:
    explicit FailedZwoSend(const char* command) : previous_(util::send_syscall_for_testing().load()) {
        command_.store(command);
        util::send_syscall_for_testing().store(send);
    }
    ~FailedZwoSend() { util::send_syscall_for_testing().store(previous_); }
    FailedZwoSend(const FailedZwoSend&) = delete;
    FailedZwoSend& operator=(const FailedZwoSend&) = delete;

private:
    static ssize_t send(int fd, const void* data, std::size_t size, int flags) {
        if (std::string_view(static_cast<const char*>(data), size) == command_.load()) {
            errno = ENOBUFS;
            return -1;
        }
        return ::send(fd, data, size, flags);
    }
    inline static std::atomic<const char*> command_{""};
    util::SendFn previous_;
};

class FakeZwoMount {
public:
    using virtual_duration = std::chrono::nanoseconds;

    /// @param clock the TaskClock the driver under test also reads (a FakeTaskClock in every test)
    /// @param identity the ":GVP#" reply, an AM-family model
    explicit FakeZwoMount(util::TaskClock& clock, std::string identity = "AM5N")
        : FakeZwoMount(clock, nullptr, std::move(identity)) {}

    /// ConformU mode (#2692): answers from a FakeMountMotionModel built from @p motion (see the file comment).
    /// @param clock the TaskClock the driver under test reads (only the fault knobs' bookkeeping uses it)
    FakeZwoMount(util::TaskClock& clock, FakeMountMotionModel::Config motion, std::string identity = "AM5N")
        : FakeZwoMount(clock, std::make_unique<FakeMountMotionModel>(std::move(motion)), std::move(identity)) {}

    ~FakeZwoMount() { release(); }

    /// The model setup of the fake ConformU row: the made-up Sydney Opera House site (never a real observing site)
    /// and a 6 degree/s GOTO, the 1440x sidereal top rate of an AM5.
    static FakeMountMotionModel::Config conformu_motion_config() {
        FakeMountMotionModel::Config config;
        config.latitude_degrees = -33.856784;
        config.longitude_degrees = 151.215297;
        config.slew_deg_per_s = 6.0;
        return config;
    }

    /// The motion model of a ConformU-mode mount; null for the scripted default.
    FakeMountMotionModel* motion() const { return motion_.get(); }

    /// One command in (without its '#'), the reply out: the wire exchange, for a case that drives the mount directly.
    std::string respond_to(const std::string& command) { return answer(command); }

    FakeZwoMount(const FakeZwoMount&) = delete;
    FakeZwoMount& operator=(const FakeZwoMount&) = delete;

    bool ok() const { return server_.ok(); }
    int port() const { return server_.port(); }

    // ---- Knobs ----------------------------------------------------------

    /// Virtual time a ":MS#" GOTO, a ":hP#" park and a ":hC#" home take. Default 5 s.
    void set_slew_duration(virtual_duration duration) {
        std::lock_guard<std::mutex> lock(mutex_);
        slew_duration_ = duration;
    }

    /// The GOTO lands short of Dec by @p arcsec (RA exact).
    void set_land_short_by(double arcsec) {
        std::lock_guard<std::mutex> lock(mutex_);
        land_short_by_arcsec_ = arcsec;
    }

    /// Answer the next @p times ":MS#" with @p reply ("2", "e3", "e5", "e7"), then accept ("0"). A negative count
    /// rejects every GOTO.
    void reject_goto(std::string reply, int times = -1) {
        std::lock_guard<std::mutex> lock(mutex_);
        goto_reply_ = std::move(reply);
        goto_rejections_ = times;
    }

    /// Answer the next @p times commands that start with @p prefix with @p reply (a negative count: every one),
    /// whatever the mount's state, e.g. "e4" to ":SMMC" for a mount still settling. One rule per prefix: a second
    /// call for the same prefix replaces it, and a count of 0 removes it. Rules for different prefixes stack.
    void override_reply(std::string prefix, std::string reply, int times = -1) {
        override_wire_reply(std::move(prefix), reply + "#", times);
    }

    /// The next @p times commands that start with @p prefix are received and counted but get no reply, as when the
    /// mount stops answering (a negative count: every one; 0 removes the rule). Shares the rule slot of
    /// override_reply() for the same prefix.
    void go_silent(std::string prefix, int times = -1) { override_wire_reply(std::move(prefix), {}, times); }

    /// Exact wire bytes, including any terminators, for incomplete or repeated frames.
    void override_wire_reply(std::string prefix, std::string reply, int times) {
        std::lock_guard<std::mutex> lock(mutex_);
        std::erase_if(rules_, [&](const Rule& rule) { return rule.prefix == prefix; });
        if (times != 0) rules_.push_back({std::move(prefix), std::move(reply), times});
    }

    /// The reply to the next command that starts with @p prefix (and every later one until release()) blocks in
    /// the mount, so a test holds a transaction in flight. Transport latency in real time.
    void hold_reply(std::string prefix) {
        std::lock_guard<std::mutex> lock(hold_mutex_);
        hold_prefix_ = std::move(prefix);
        held_ = false;
        released_ = false;
    }
    /// True once a held reply is waiting (the command is already counted).
    bool wait_until_held(std::chrono::milliseconds real_timeout) {
        std::unique_lock<std::mutex> lock(hold_mutex_);
        return hold_cv_.wait_for(lock, real_timeout, [&] { return held_; });
    }
    void release() {
        {
            std::lock_guard<std::mutex> lock(hold_mutex_);
            released_ = true;
            hold_prefix_.clear();
        }
        hold_cv_.notify_all();
    }

    /// Every command waits this long (real time) before it is answered.
    void set_reply_delay(std::chrono::milliseconds delay) { reply_delay_ms_.store(static_cast<int>(delay.count())); }

    /// The next @p n ":Q" are received and counted but stop nothing, as a mount that misses a stop (#2408).
    void ignore_stops(int n) {
        std::lock_guard<std::mutex> lock(mutex_);
        ignored_stops_ = n;
    }

    /// The directional stops (":Qe", ":Qw", ":Qn", ":Qs") are received and counted but stop nothing while on, as a
    /// mount that keeps jogging through a stop (#2651).
    void set_ignore_axis_stops(bool on) {
        std::lock_guard<std::mutex> lock(mutex_);
        ignore_axis_stops_ = on;
    }
    /// While a jog runs on the second axis (":Mn" or ":Ms"), every position read moves that axis's coordinate by
    /// @p degrees: ":GD", and ":GA" with ":GR" on an alt-az mount, where a jog on either axis moves the sky position
    /// (#2651).
    void set_second_axis_drift(double degrees) {
        std::lock_guard<std::mutex> lock(mutex_);
        second_axis_drift_degrees_ = degrees;
    }

    /// The mount keeps reporting "slewing" past slew_end until cleared (a GOTO that never settles).
    void hold_running(bool on) {
        std::lock_guard<std::mutex> lock(mutex_);
        hold_running_ = on;
    }

    /// ":GU#" flags with no motion behind them: 'L' low power, 'S' / 's' RA / Dec stall, 'Z' instead of 'G'.
    void set_low_power(bool on) {
        std::lock_guard<std::mutex> lock(mutex_);
        low_power_ = on;
    }
    void set_stall(bool ra, bool dec) {
        std::lock_guard<std::mutex> lock(mutex_);
        ra_stall_ = ra;
        dec_stall_ = dec;
    }
    void set_alt_az(bool on) {
        std::lock_guard<std::mutex> lock(mutex_);
        alt_az_ = on;
    }
    /// The next GOTO starts, and its ":MS" answers @p reply instead of "0" (scripted mode).
    void answer_started_goto(std::string reply) {
        std::lock_guard<std::mutex> lock(mutex_);
        goto_answer_ = std::move(reply);
    }
    /// The mount moves with no GOTO, jog or park from the driver (a slew from the hand controller): ":GU" lacks 'N'
    /// until cleared.
    void set_moving(bool on) {
        std::lock_guard<std::mutex> lock(mutex_);
        moving_ = on;
    }

    /// ":hP" is received but does nothing while tracking is on, as on an AM5 with firmware 1.8.8 (open-astro#2097).
    void set_ignore_park_while_tracking(bool on) {
        std::lock_guard<std::mutex> lock(mutex_);
        ignore_park_while_tracking_ = on;
    }

    /// ":SMMC" moves the mount's own coordinates to the sync position, as an LX200-style sync does (#2492). Off by
    /// default: the mount keeps its position and only answers.
    void set_sync_applies(bool on) {
        std::lock_guard<std::mutex> lock(mutex_);
        sync_applies_ = on;
    }

    /// How the mount takes ":Rg" (#2462): every payload (the default), only the x15 encoding (a payload above 1.0,
    /// stored as sent; ":Ggr#" answers it and the wrapper divides it by 15), or none (the rate never changes).
    enum class GuideRateEncoding { Any, ScaledOnly, None };
    void set_guide_rate_encoding(GuideRateEncoding encoding) {
        std::lock_guard<std::mutex> lock(mutex_);
        guide_rate_encoding_ = encoding;
    }

    /// The next command that starts with @p prefix waits @p delay in real time before it is answered (one shot).
    void delay_next(std::string prefix, std::chrono::milliseconds delay) {
        std::lock_guard<std::mutex> lock(delay_mutex_);
        delay_prefix_ = std::move(prefix);
        delay_ms_ = static_cast<int>(delay.count());
        delay_done_ = false;
    }
    /// True once the reply held by delay_next() has been written to the socket (not merely computed), so a test
    /// can order a later exchange behind a late reply.
    bool wait_for_delayed_reply(std::chrono::milliseconds real_timeout) {
        const auto deadline = std::chrono::steady_clock::now() + real_timeout;
        for (;;) {
            {
                std::lock_guard<std::mutex> lock(delay_mutex_);
                if (delay_done_ && server_.replies_sent() >= replies_owed_.load()) return true;
            }
            if (std::chrono::steady_clock::now() >= deadline) return false;
            std::this_thread::yield();
        }
    }

    /// RST every accepted connection; the listener stays up, so a reconnect is served. Waits up to @p wait for each
    /// handler to close (FakeMountServer::drop_connections); a handler held in hold_reply() cannot close before
    /// release(), so a case that drops a held link passes 0ms (#3274).
    bool drop_link(std::chrono::milliseconds wait = std::chrono::milliseconds(2000)) {
        return server_.drop_connections(wait);
    }
    void reset_connections() { server_.reset_connections(); }

    void set_position(double ra_hours, double dec_degrees) {
        std::lock_guard<std::mutex> lock(mutex_);
        settle_locked();
        ra_hours_ = ra_hours;
        dec_degrees_ = dec_degrees;
        at_home_ = false;
    }
    void set_tracking(bool on) {
        std::lock_guard<std::mutex> lock(mutex_);
        tracking_ = on;
    }
    /// ":Gps#" digit: 0 not parked, 1 in progress, 2 parked, 3 error.
    void set_park_state(int state) {
        std::lock_guard<std::mutex> lock(mutex_);
        park_state_ = state;
        park_pending_ = false;
    }
    /// The ":GMTI#" payload, "MM/DD/YYYY&HH:MM:SS&+HH:MM"; a ":SMTI" write replaces it.
    void set_time_reply(std::string reply) {
        std::lock_guard<std::mutex> lock(mutex_);
        time_reply_ = std::move(reply);
    }

    // ---- State ----------------------------------------------------------
    // A driver call that ends on a blind command (":Me", ":Mg", ":Q") returns while the command is still on its way, so
    // each accessor here and in the command record first waits until the mount has taken what was sent. A command it
    // holds or delays counts as taken: it is recorded, and its effect comes with its answer.

    bool slewing() {
        take_sent();
        std::lock_guard<std::mutex> lock(mutex_);
        return slewing_locked();
    }
    double ra_hours() {
        take_sent();
        std::lock_guard<std::mutex> lock(mutex_);
        settle_locked();
        return ra_hours_;
    }
    double dec_degrees() {
        take_sent();
        std::lock_guard<std::mutex> lock(mutex_);
        settle_locked();
        return dec_degrees_;
    }
    bool tracking() {
        take_sent();
        std::lock_guard<std::mutex> lock(mutex_);
        return tracking_;
    }
    int park_state() {
        take_sent();
        std::lock_guard<std::mutex> lock(mutex_);
        settle_locked();
        return park_state_;
    }
    bool jogging() {
        take_sent();
        std::lock_guard<std::mutex> lock(mutex_);
        return jog_[0] || jog_[1] || jog_[2] || jog_[3];
    }
    /// The axes with a jog on (0: east or west, 1: north or south): the MoveAxis cap bodies (#2651) a case has running.
    int jogging_axes() {
        take_sent();
        std::lock_guard<std::mutex> lock(mutex_);
        return static_cast<int>(jog_[0] || jog_[1]) + static_cast<int>(jog_[2] || jog_[3]);
    }
    /// At the home position: a ":hC" slew has landed and nothing has moved the mount since.
    bool at_home() {
        take_sent();
        std::lock_guard<std::mutex> lock(mutex_);
        settle_locked();
        return at_home_;
    }
    /// ":TQ" 0 sidereal, ":TL" 1 lunar, ":TS" 2 solar; ":GT#" reports it.
    int tracking_rate() {
        take_sent();
        std::lock_guard<std::mutex> lock(mutex_);
        return tracking_rate_;
    }
    /// The last ":Rv" move rate, a sidereal multiple (the wire sends "NNNN.NN", not an index).
    double move_rate() {
        take_sent();
        std::lock_guard<std::mutex> lock(mutex_);
        return move_rate_;
    }
    /// The last ":Rg" payload; ":Ggr#" answers it.
    std::string guide_rate() {
        take_sent();
        std::lock_guard<std::mutex> lock(mutex_);
        return guide_rate_;
    }

    // ---- Command record ---------------------------------------------------

    std::vector<std::string> commands() const {
        take_sent();
        std::lock_guard<std::mutex> lock(record_mutex_);
        return commands_;
    }
    /// Commands received that start with @p prefix (the trailing '#' is not part of the match).
    int count(const std::string& prefix) const {
        take_sent();
        std::lock_guard<std::mutex> lock(record_mutex_);
        return static_cast<int>(std::count_if(commands_.begin(), commands_.end(), [&](const std::string& command) {
            return command.rfind(prefix, 0) == 0;
        }));
    }
    bool wait_for_count(const std::string& prefix, int n, std::chrono::milliseconds real_timeout) {
        const auto deadline = std::chrono::steady_clock::now() + real_timeout;
        while (count(prefix) < n) {
            if (std::chrono::steady_clock::now() >= deadline) return false;
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        return true;
    }

private:
    void take_sent() const {
        {
            // A held mount takes nothing more before release().
            std::lock_guard<std::mutex> lock(hold_mutex_);
            if (held_ && !released_) return;
        }
        static_cast<void>(server_.wait_received());
    }

    // The model is a member before server_, so the server's threads never see it half built. A modelled mount ignores
    // ":hP" while tracking is on, as an AM5 on firmware 1.8.8 does (open-astro#2097).
    FakeZwoMount(util::TaskClock& clock, std::unique_ptr<FakeMountMotionModel> motion, std::string identity)
        : clock_(clock),
          identity_(std::move(identity)),
          motion_(std::move(motion)),
          ignore_park_while_tracking_(motion_ != nullptr),
          server_([this](const std::string& chunk) { return receive(chunk); }) {}

    // Slewing only while a GOTO / park is within its virtual window (or held running), a jog is on or the mount is
    // set moving.
    bool slewing_locked() {
        settle_locked();
        return moving_ || slew_active_ || jog_[0] || jog_[1] || jog_[2] || jog_[3];
    }

    // Lands a finished GOTO / park / home once virtual time reaches slew_end.
    void settle_locked() {
        if (!slew_active_ || hold_running_ || clock_.now() < slew_end_) return;
        slew_active_ = false;
        ra_hours_ = goto_ra_;
        dec_degrees_ = std::clamp(goto_dec_ - land_short_by_arcsec_ / 3600.0, -90.0, 90.0);
        if (park_pending_) {
            park_pending_ = false;
            park_state_ = 2;
        }
        if (home_pending_) {
            home_pending_ = false;
            at_home_ = true;
            homed_ = true;
        }
    }

    // Any new motion leaves home and ends a pending park or home.
    void start_slew_locked() {
        settle_locked();
        slew_active_ = true;
        goto_ra_ = target_ra_;
        goto_dec_ = target_dec_;
        slew_end_ = clock_.now() + slew_duration_;
        at_home_ = false;
        park_pending_ = false;
        home_pending_ = false;
    }

    // ":Mg" + direction (n, s, e, w) + four-digit milliseconds: n/s guide Dec ('t'), e/w guide RA ('T').
    void start_guide_locked(const std::string& command) {
        if (command.size() < 5) return;
        const auto end = clock_.now() + std::chrono::milliseconds(std::atoi(command.c_str() + 4));
        if (command[3] == 'e' || command[3] == 'w') {
            ra_guide_end_ = end;
        } else {
            dec_guide_end_ = end;
        }
    }

    void maybe_hold(const std::string& command) {
        std::unique_lock<std::mutex> lock(hold_mutex_);
        if (hold_prefix_.empty() || released_ || command.rfind(hold_prefix_, 0) != 0) return;
        FakeMountServer::note_taken();
        held_ = true;
        hold_cv_.notify_all();
        hold_cv_.wait(lock, [&] { return released_; });
    }

    static std::string hms(double hours) {
        const int total = static_cast<int>(std::lround(std::fmod(hours + 24.0, 24.0) * 3600.0)) % 86400;
        char buf[16];
        std::snprintf(buf, sizeof(buf), "%02d:%02d:%02d", total / 3600, (total % 3600) / 60, total % 60);
        return buf;
    }
    static std::string dms(double degrees) {
        const int total = static_cast<int>(std::lround(std::abs(degrees) * 3600.0));
        char buf[24];
        std::snprintf(buf, sizeof(buf), "%c%02d*%02d:%02d", degrees < 0.0 ? '-' : '+', total / 3600,
                      (total % 3600) / 60, total % 60);
        return buf;
    }
    // "HH:MM:SS" or "+DD*MM:SS" / "+DD:MM:SS": sign, then up to three numbers split on any non-digit.
    static double sexagesimal(const std::string& text) {
        std::size_t pos = 0;
        const bool negative = !text.empty() && text[0] == '-';
        if (!text.empty() && (text[0] == '+' || text[0] == '-')) ++pos;
        double value = 0.0, scale = 1.0;
        while (pos < text.size() && scale >= 1.0 / 3600.0 * 0.5) {
            std::size_t used = 0;
            const int part = std::atoi(text.c_str() + pos);
            while (pos + used < text.size() && std::isdigit(static_cast<unsigned char>(text[pos + used]))) ++used;
            value += part * scale;
            scale /= 60.0;
            pos += used + 1;
        }
        return negative ? -value : value;
    }

    std::string receive(const std::string& chunk) {
        std::string response;
        std::string owed;
        {
            std::lock_guard<std::mutex> lock(frame_mutex_);
            pending_ += chunk;
            for (auto end = pending_.find('#'); end != std::string::npos; end = pending_.find('#')) {
                owed = pending_.substr(0, end + 1);
                pending_.erase(0, end + 1);
                const std::string command = owed.substr(0, owed.size() - 1);
                {
                    std::lock_guard<std::mutex> record(record_mutex_);
                    commands_.push_back(command);
                }
                maybe_hold(command);
                if (const int delay = reply_delay_ms_.load(); delay > 0) {
                    FakeMountServer::note_taken();
                    std::this_thread::sleep_for(std::chrono::milliseconds(delay));
                }
                delay_once(command);
                response += answer(command);
            }
        }
        if (!response.empty()) replies_owed_.fetch_add(1);  // one send per chunk, in the server
        finish_delay();
        return response;
    }

    // delay_next(): sleep once, in real time, for the first command with the armed prefix.
    void delay_once(const std::string& command) {
        int delay = 0;
        {
            std::lock_guard<std::mutex> lock(delay_mutex_);
            if (delay_ms_ <= 0 || delay_prefix_.empty() || command.rfind(delay_prefix_, 0) != 0) return;
            delay = delay_ms_;
            delay_ms_ = 0;
            delayed_command_ = true;
        }
        FakeMountServer::note_taken();
        std::this_thread::sleep_for(std::chrono::milliseconds(delay));
    }
    void finish_delay() {
        std::lock_guard<std::mutex> lock(delay_mutex_);
        if (delayed_command_) {
            delayed_command_ = false;
            delay_done_ = true;
        }
    }

    // One reply per command the wrapper reads a reply to; blind and unknown commands get none (header comment).
    std::string answer(const std::string& command) {
        std::lock_guard<std::mutex> lock(mutex_);
        auto starts = [&](const char* prefix) { return command.rfind(prefix, 0) == 0; };
        for (auto rule = rules_.begin(); rule != rules_.end(); ++rule) {
            if (!starts(rule->prefix.c_str())) continue;
            std::string reply = rule->reply;
            if (rule->times > 0 && --rule->times == 0) rules_.erase(rule);
            return reply;
        }
        if (command == ":GVP") return identity_ + "#";
        if (command == ":GMA") return "012345ABCDEF#";
        if (motion_) {
            if (auto reply = answer_modelled(command)) return *reply;
        }
        if (command == ":GU") {  // the wrapper's table: n N L H S s T t, then G or Z
            const bool moving = slewing_locked();
            const auto now = clock_.now();
            std::string flags;
            if (!tracking_) flags += 'n';
            if (!moving) flags += 'N';
            if (low_power_) flags += 'L';
            if (at_home_ && !moving) flags += 'H';
            if (ra_stall_) flags += 'S';
            if (dec_stall_) flags += 's';
            if (now < ra_guide_end_) flags += 'T';
            if (now < dec_guide_end_) flags += 't';
            return flags + (alt_az_ ? "Z#" : "G#");
        }
        if (command == ":GR") {
            settle_locked();
            if (alt_az_ && second_axis_drifts_locked()) ra_hours_ += second_axis_drift_degrees_ / 15.0;
            return hms(ra_hours_) + "#";
        }
        if (command == ":GD") {
            settle_locked();
            if (second_axis_drifts_locked()) dec_degrees_ += second_axis_drift_degrees_;
            return dms(dec_degrees_) + "#";
        }
        if (command == ":Gr") return hms(target_ra_) + "#";
        if (command == ":Gd") return dms(target_dec_) + "#";
        if (command == ":GAT") return tracking_ ? "1#" : "0#";
        if (command == ":GT") return std::to_string(tracking_rate_) + "#";
        if (command == ":Ggr") return guide_rate_ + "#";
        if (command == ":GS") return "00:00:00#";
        if (command == ":Gm") return "W#";
        if (command == ":Gh") return homed_ ? "1#" : "0#";
        if (command == ":GA") {
            if (alt_az_ && second_axis_drifts_locked()) altitude_degrees_ += second_axis_drift_degrees_;
            return dms(altitude_degrees_) + "#";
        }
        if (command == ":GZ") return "180*00:00#";
        if (command == ":GMGE") return site_reply_ + "#";
        if (command == ":GMTI") return time_reply_ + "#";
        if (command == ":Gps") {
            settle_locked();
            return std::to_string(park_state_) + "#";
        }
        if (starts(":Sr") && command.size() > 3) {
            target_ra_ = sexagesimal(command.substr(3));
            return "1#";
        }
        if (starts(":Sd") && command.size() > 3) {
            target_dec_ = sexagesimal(command.substr(3));
            return "1#";
        }
        if (starts(":SMGE")) {
            site_reply_ = command.substr(5);
            return "1#";
        }
        if (starts(":SMTI")) {
            time_reply_ = command.substr(5);
            return "1#";
        }
        if (command == ":MS") {
            if (goto_rejections_ != 0 && !goto_reply_.empty()) {
                if (goto_rejections_ > 0) --goto_rejections_;
                return goto_reply_ + "#";
            }
            park_state_ = park_state_ == 2 ? park_state_ : 0;
            start_slew_locked();
            return std::exchange(goto_answer_, "0") + "#";
        }
        if (command == ":Q" && ignored_stops_ > 0) {
            --ignored_stops_;
            return {};
        }
        if (command == ":Q") {
            // TODO: no rig evidence confirms that ":Q" stops jogs; the fake clears them so an abort leaves nothing
            // moving. Confirm on an AM mount before a test relies on it.
            for (bool& jog : jog_) jog = false;
            settle_locked();
            if (slew_active_) {  // frozen where it is: the start position, as the fake reports it while moving
                slew_active_ = false;
                park_pending_ = false;
            }
            return {};
        }
        if (command == ":Qe" || command == ":Qw" || command == ":Qn" || command == ":Qs") {
            if (!ignore_axis_stops_) jog_[jog_index(command[2])] = false;
            return {};
        }
        if (command == ":Me" || command == ":Mw" || command == ":Mn" || command == ":Ms") {
            jog_[jog_index(command[2])] = true;
            at_home_ = false;
            return {};
        }
        if (starts(":Mg")) {
            start_guide_locked(command);
            return {};
        }
        if (command == ":TQ" || command == ":TL" || command == ":TS") {
            tracking_rate_ = command == ":TQ" ? 0 : command == ":TL" ? 1 : 2;
            return {};
        }
        if (starts(":Rv")) {
            move_rate_ = std::atof(command.c_str() + 3);
            return {};
        }
        if (starts(":Rg")) {
            const std::string payload = command.substr(3);
            const bool scaled = std::atof(payload.c_str()) > 1.0;
            if (guide_rate_encoding_ == GuideRateEncoding::Any ||
                (guide_rate_encoding_ == GuideRateEncoding::ScaledOnly && scaled)) {
                guide_rate_ = payload;
            }
            return {};
        }
        if (command == ":Te") {
            tracking_ = true;
            return "1#";
        }
        if (command == ":Td") {
            tracking_ = false;
            return "1#";
        }
        if (command == ":hP") {
            if (ignore_park_while_tracking_ && tracking_) return {};
            target_ra_ = ra_hours_;
            target_dec_ = dec_degrees_;
            start_slew_locked();
            park_state_ = 1;
            park_pending_ = true;
            return {};
        }
        if (command == ":hC") {
            target_ra_ = 0.0;
            target_dec_ = 0.0;
            start_slew_locked();
            home_pending_ = true;
            return {};
        }
        if (command == ":Spu") {
            park_state_ = 0;
            return "1#";
        }
        if (starts(":SMMC")) {
            const auto amp = command.find('&');
            if (sync_applies_ && amp != std::string::npos) {
                settle_locked();
                ra_hours_ = sexagesimal(command.substr(5, amp - 5));
                dec_degrees_ = sexagesimal(command.substr(amp + 1));
            }
            return "N/A#";  // the wrapper accepts an empty or N/A answer to a sync
        }
        if (command == ":Sp01" || command == ":CM") return "1#";
        return {};
    }

    // ---- ConformU mode: the commands the motion model answers (#2692) ----

    // "DDD*MM:SS", the unsigned azimuth the wrapper's parse_angle_triplet(.., false) reads.
    static std::string azimuth_text(double degrees) {
        const int total = static_cast<int>(std::lround(std::fmod(degrees + 360.0, 360.0) * 3600.0)) % (360 * 3600);
        char buf[24];
        std::snprintf(buf, sizeof(buf), "%03d*%02d:%02d", total / 3600, (total % 3600) / 60, total % 60);
        return buf;
    }

    // The mount's UTC: the model's clock plus what a ":SMTI" write moved it by.
    std::time_t mount_utc_locked() const {
        return std::chrono::system_clock::to_time_t(motion_->now()) + static_cast<std::time_t>(clock_offset_s_);
    }

    // The park and home slews that have landed since the last read.
    void settle_modelled_locked(const FakeMountMotionModel::State& s) {
        if (s.slewing) return;
        if (home_pending_) {
            home_pending_ = false;
            homed_ = s.at_home;
        }
        park_pending_ = false;
    }

    // The sidereal multiple one guide pulse runs at: ":Rg" 0.10-0.90, or that times 15 on a firmware that scales it.
    double guide_multiple_locked() const {
        const double payload = std::atof(guide_rate_.c_str());
        return payload > 1.0 ? payload / 15.0 : payload;
    }

    // nullopt: the command is answered by the scripted switch below (identity, targets, rates, faults). An empty
    // string is a blind command, which gets no reply.
    std::optional<std::string> answer_modelled(const std::string& command) {
        using Axis = FakeMountMotionModel::Axis;
        auto starts = [&](const char* prefix) { return command.rfind(prefix, 0) == 0; };
        const auto s = motion_->state();
        settle_modelled_locked(s);

        if (command == ":GU") {  // the wrapper's table: n N L H S s T t, then G or Z
            const bool moving = s.slewing || s.axis_moving[0] || s.axis_moving[1];
            std::string flags;
            if (!s.tracking) flags += 'n';
            if (!moving) flags += 'N';
            if (low_power_) flags += 'L';
            if (s.at_home && !moving) flags += 'H';
            if (ra_stall_) flags += 'S';
            if (dec_stall_) flags += 's';
            if (motion_->pulse_active(Axis::Ra)) flags += 'T';
            if (motion_->pulse_active(Axis::Dec)) flags += 't';
            return flags + "G#";
        }
        if (command == ":GR") return hms(s.ra_hours) + "#";
        if (command == ":GD") return dms(s.dec_degrees) + "#";
        if (command == ":GA") return dms(motion_->altitude_degrees()) + "#";
        if (command == ":GZ") return azimuth_text(motion_->azimuth_degrees()) + "#";
        if (command == ":GS") return hms(motion_->lst_hours()) + "#";
        if (command == ":Gm") return std::string(s.pier_side == 0 ? "W" : "E") + "#";
        if (command == ":GAT") return s.tracking ? "1#" : "0#";
        if (command == ":Gh") return homed_ ? "1#" : "0#";
        if (command == ":Gps") return std::string(s.parked ? "2" : park_pending_ && s.slewing ? "1" : "0") + "#";
        if (command == ":GMGE") {  // latitude & west-positive longitude
            return dms(motion_->site_latitude_degrees()) + "&" + dms(-motion_->site_longitude_degrees()) + "#";
        }
        if (starts(":SMGE")) {
            const auto amp = command.find('&');
            if (amp == std::string::npos) return "0#";
            motion_->set_site(sexagesimal(command.substr(5, amp - 5)), -sexagesimal(command.substr(amp + 1)));
            return "1#";
        }
        if (command == ":GMTI") {
            const std::time_t t = mount_utc_locked();
            std::tm tm{};
            gmtime_r(&t, &tm);
            char buf[40];
            std::snprintf(buf, sizeof(buf), "%02d/%02d/%02d&%02d:%02d:%02d&+00:00#", tm.tm_mon + 1, tm.tm_mday,
                          tm.tm_year % 100, tm.tm_hour, tm.tm_min, tm.tm_sec);
            return std::string(buf);
        }
        if (starts(":SMTI")) {  // "MM/DD/YY&HH:MM:SS&+HH:MM"; the zone is what is added to local time to get UTC
            int month = 0, day = 0, year = 0, hour = 0, minute = 0, second = 0, zone_h = 0, zone_m = 0;
            char sign = '+';
            if (std::sscanf(command.c_str() + 5, "%d/%d/%d&%d:%d:%d&%c%d:%d", &month, &day, &year, &hour, &minute,
                            &second, &sign, &zone_h, &zone_m) < 8) {
                return "0#";
            }
            std::tm tm{};
            tm.tm_mon = month - 1;
            tm.tm_mday = day;
            tm.tm_year = 100 + year;
            tm.tm_hour = hour;
            tm.tm_min = minute;
            tm.tm_sec = second;
            const int zone_s = (zone_h * 60 + zone_m) * 60 * (sign == '-' ? -1 : 1);
            clock_offset_s_ = static_cast<std::int64_t>(timegm(&tm)) + zone_s -
                              static_cast<std::int64_t>(std::chrono::system_clock::to_time_t(motion_->now()));
            return "1#";
        }

        if (command == ":MS") {
            if (goto_rejections_ != 0 && !goto_reply_.empty()) {
                if (goto_rejections_ > 0) --goto_rejections_;
                return goto_reply_ + "#";
            }
            if (motion_->altitude_degrees_of(target_ra_, target_dec_) < 0.0) return "e5#";  // under the horizon
            (void)motion_->goto_radec(target_ra_, target_dec_);
            park_pending_ = home_pending_ = false;
            return "0#";
        }
        if (command == ":Q" && ignored_stops_ > 0) {
            --ignored_stops_;
            return std::string{};
        }
        if (command == ":Q") {
            motion_->stop();
            park_pending_ = home_pending_ = false;
            return std::string{};
        }
        if (command == ":Qe" || command == ":Qw" || command == ":Qn" || command == ":Qs") {
            if (!ignore_axis_stops_)
                motion_->move_axis(command[2] == 'e' || command[2] == 'w' ? Axis::Ra : Axis::Dec, 0.0);
            return std::string{};
        }
        if (command == ":Me" || command == ":Mw" || command == ":Mn" || command == ":Ms") {
            const double rate = move_rate_ * FakeMountMotionModel::kSiderealDegPerSec;
            const bool raise = command[2] == 'e' || command[2] == 'n';  // east raises RA, north raises Dec
            motion_->move_axis(command[2] == 'e' || command[2] == 'w' ? Axis::Ra : Axis::Dec, raise ? rate : -rate);
            return std::string{};
        }
        if (starts(":Mg") && command.size() >= 5) {  // ":Mg" + n, s, e or w + four-digit milliseconds
            const bool ra = command[3] == 'e' || command[3] == 'w';
            const bool raise = command[3] == 'e' || command[3] == 'n';
            const double rate = guide_multiple_locked() * FakeMountMotionModel::kSiderealDegPerSec;
            motion_->pulse(ra ? Axis::Ra : Axis::Dec, raise ? rate : -rate,
                           std::chrono::milliseconds(std::atoi(command.c_str() + 4)));
            return std::string{};
        }
        if (command == ":Te" || command == ":Td") {
            motion_->set_tracking(command == ":Te");
            return "1#";
        }
        if (command == ":hP") {
            if (ignore_park_while_tracking_ && s.tracking) return std::string{};
            motion_->park();
            park_pending_ = true;
            home_pending_ = false;
            return std::string{};
        }
        if (command == ":hC") {
            motion_->go_home();
            home_pending_ = true;
            park_pending_ = false;
            return std::string{};
        }
        if (command == ":Spu") {
            motion_->unpark();
            return "1#";
        }
        if (starts(":SMMC")) {  // "HH:MM:SS&sDD*MM:SS": the mount's pointing is now the written position
            const auto amp = command.find('&');
            if (amp == std::string::npos) return "0#";
            motion_->set_position(sexagesimal(command.substr(5, amp - 5)), sexagesimal(command.substr(amp + 1)));
            return "N/A#";  // the wrapper accepts an empty or N/A answer to a sync
        }
        if (command == ":CM") {
            motion_->set_position(target_ra_, target_dec_);
            return "1#";
        }
        return std::nullopt;
    }

    static std::size_t jog_index(char axis) {
        switch (axis) {
            case 'e':
                return 0;
            case 'w':
                return 1;
            case 'n':
                return 2;
            default:
                return 3;
        }
    }

    util::TaskClock& clock_;
    const std::string identity_;
    const std::unique_ptr<FakeMountMotionModel> motion_;  // ConformU mode only

    std::mutex mutex_;  // mount state; under it only the clock's now() and, in ConformU mode, motion_ (its own leaf)
    virtual_duration slew_duration_ = std::chrono::seconds(5);
    double land_short_by_arcsec_ = 0.0;
    std::string goto_reply_;
    int goto_rejections_ = 0;
    struct Rule {
        std::string prefix, reply;
        int times;
    };
    std::vector<Rule> rules_;
    bool moving_ = false;
    std::string goto_answer_ = "0";
    bool hold_running_ = false;
    int ignored_stops_ = 0;
    bool slew_active_ = false;
    util::TaskClock::clock::time_point slew_end_{};
    double ra_hours_ = 12.0, dec_degrees_ = 45.0;
    double target_ra_ = 12.0, target_dec_ = 45.0;
    // Where the running slew lands: a refused ":MS" leaves it alone.
    // TODO(#3921): unknown on a real mount: whether ":Sr"/":Sd" for a target it then refuses move the end of a slew
    // that is already running.
    double goto_ra_ = 12.0, goto_dec_ = 45.0;
    bool tracking_ = true;
    bool ignore_park_while_tracking_;
    int tracking_rate_ = 0;
    double move_rate_ = 0.0;
    std::string guide_rate_ = "0.50";
    GuideRateEncoding guide_rate_encoding_ = GuideRateEncoding::Any;
    bool sync_applies_ = false;
    int park_state_ = 0;
    bool park_pending_ = false;
    bool home_pending_ = false;
    bool at_home_ = false;
    bool homed_ = false;  // ":Gh#": a home search has completed since power-on
    std::int64_t clock_offset_s_ = 0;  // ConformU mode: the mount's clock less the model's, set by ":SMTI"
    bool low_power_ = false, ra_stall_ = false, dec_stall_ = false, alt_az_ = false;
    util::TaskClock::clock::time_point ra_guide_end_{}, dec_guide_end_{};
    bool jog_[4] = {false, false, false, false};
    bool ignore_axis_stops_ = false;
    double second_axis_drift_degrees_ = 0.0;
    double altitude_degrees_ = 45.0;  // ":GA"
    bool second_axis_drifts_locked() const { return second_axis_drift_degrees_ != 0.0 && (jog_[2] || jog_[3]); }
    std::string site_reply_ = "-33*51:24&-151*12:55";  // ":GMGE" lat&lon, west-positive: -33.856784, 151.215297 E
    std::string time_reply_ = "01/02/2026&03:04:05&+00:00";

    std::mutex frame_mutex_;  // one connection's partial command
    std::string pending_;

    mutable std::mutex record_mutex_;
    std::vector<std::string> commands_;

    mutable std::mutex hold_mutex_;
    std::condition_variable hold_cv_;
    std::string hold_prefix_;
    bool held_ = false;
    bool released_ = true;
    std::atomic<int> reply_delay_ms_{0};

    std::mutex delay_mutex_;
    std::string delay_prefix_;
    int delay_ms_ = 0;
    bool delayed_command_ = false;  // a delay_next() command is being answered
    bool delay_done_ = false;
    std::atomic<std::uint64_t> replies_owed_{0};  // non-empty replies handed to the server

    FakeMountServer server_;  // last: its threads call receive() until this is destroyed first
};

}  // namespace alpacacore::test
