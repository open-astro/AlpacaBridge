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

// A Rainbow Astro RST/MC mount (HUBO-i controller) for the Rainbow Astro telescope driver tests and the fake ConformU
// row (decision 0015). One stateful responder, respond(), behind both transports: loopback TCP through a
// FakeMountServer (the mount's WiFi access point) or a pty through PtyPair (the FTDI USB cable). Motion comes from one
// FakeMountMotionModel: a GOTO, an alt/az GOTO (the host-side park), a home search, a jog and a guide pulse move the
// reported position over time on the model's clock, which a unit case binds to its FakeTaskClock (motion_on()), so
// nothing settles at once. Every protocol line is "per vendor driver, unconfirmed on hardware"
// (AlpacaCore/external/RainbowAstro/RST-protocol.md), except the shapes tagged [H] there.
//
// The wire, as RST-protocol.md describes it:
//   - a command is ":<letters><args>#"; a query reply is ":<echoed letters><payload>#", colons in the payload included
//     (":GR21:12:12.7#", ":GL04:32:42#");
//   - :Sr and :Sd answer one bare, unterminated '1' (AckMode: loose, glued to the front of the next frame, missing, or
//     a lone '0'); every other set command is blind (no reply);
//   - the mount sends :MMx# (end of a GoTo), :CHx# (end of homing) unprompted. A GoTo or home that ends on the model's
//     clock is noticed at the next command and its frame goes out in front of that command's reply (EventPlacement:
//     before, after, or in place of the reply with the reply in a later write); a :Q# that cancels a GoTo sends :MME#
//     at once (or after set_stop_event_delay()); a refused target sends :MML#/:MMU# at once;
//   - one global rate select (:RG# :RC# :RM# :RS#) drives every later :Me/:Mw/:Ms/:Mn on BOTH axes, and a new select or
//     a write to the selected preset retimes a jog already running (the hazard of design G1);
//   - preset registers CU0-3 (guide D.D, centering/find/max DDDD, x sidereal), every :Cu write recorded;
//   - per-axis stops (:Qe RA+, :Qw RA-, :Qs Dec+, :Qn Dec-) stop only the jog in their direction; :Q# stops everything;
//   - no park command and no park state: a park is an alt/az GOTO (:Sa :Sz :MA#) the driver runs, so the fake answers
//     nothing about parking.
//
// Harsher than the mount (decision 0015 rule 4, testing.instructions.md):
//   - an unknown command, a gated command on firmware below 200625, a command while the handset has the other
//     interface or the LX200 protocol active, and a malformed set command get no reply and change nothing;
//   - a command written before the host could have read the previous :Sr/:Sd ack, a malformed or out-of-range set
//     command, a gated command on old firmware and a command the driver must never send (:SPH# :SPE# :CtU# :AL# :Af..
//     :CN..) are recorded in protocol_violations(), a ledger every link and motion case asserts empty;
//     set_drop_command_with_unread_ack() also drops the first kind;
//   - the rate select starts at Max (a driver that forgets to select jogs at the top speed), the board temperature
//     starts with a digit 0-3 (a first-digit CT classifier reads it as a tracking rate), the UTC offset is non-zero (a
//     missed sign inversion on :GG#/:SG# shows), and the lower altitude limit is the horizon.
//
// The unread-ack check, exactly: the '1' of a loose ack goes out set_ack_latency() after its :Sr/:Sd arrived (2 ms by
// default, in real time); a command that arrives before then, within kBackToBackWindow of the :Sr/:Sd, or in the same
// read as a :Sr/:Sd whose ack went out inline (latency 0), was written before the host could have read that ack. A
// host whose own ack deadline is longer than that window cannot trip it by waiting; a reader thread of this fake
// starved past the host's deadline could (a loaded runner), which no case has seen. An ack a knob withholds (glued,
// missing, delayed by delay_reply()) never makes a violation.
//
// KNOWN PARITY GAPS (what the mount does and this fake does not, or does not know):
//   - :SPH#, :SPE# (purpose unknown), :CN../:CM.. (alignment), :Af1#/:Af0# (forced flip), :AS# (serial number), :CR#
//     (auto-resume) and :AL# are not modelled: no reply, and the driver must never send the first four kinds.
//   - Whether :Cu writes persist in flash: here they persist for the life of the fake (across reconnects), the case a
//     driver must restore against.
//   - Whether :Q# or a per-axis stop stops sidereal tracking: off by default, set_global_stop_drops_tracking() and
//     set_axis_stop_drops_tracking() turn it on.
//   - The N/S sense per pier side: :Ms# raises Dec on pierWest and lowers it on pierEast, :Mn# the reverse (RST-135
//     ConformU 2026-12-21, firmware 260319, 46 N); applied in both hemispheres. TODO(rainbowastro-hw): the
//     southern hemisphere. The model's side follows the hour angle (a mount that tracked past the meridian and kept
//     its side needs set_pier_side_override()), so a case keeps its positions away from hour angle 0. Real pulse
//     displacement at the guide rate: a jog adds to tracking here; the mount may replace it.
//   - The pole: a Dec jog goes on through it, and :GR# then reads 12 h away with |Dec| falling again (sky_locked()),
//     at once and at Dec 90 exactly. TODO(rainbowastro-hw): what the mount reports there, and what :CY# reads past the
//     pole of a southern site (here an angle beyond -90 or 270, which the driver's over-90 rule does not turn over).
//   - Whether the mount accepts a command written while an ack is unread (set_drop_command_with_unread_ack()).
//   - A second :MS# during a GoTo retargets it here with no frame for the first; a :Q# during homing sends no frame;
//     :Mx# during a GoTo or homing is ignored; :MML#/:MMU# come at once (P§9 #8 asks whether they do).
//   - What an LX200-mode mount answers (nothing here), whether :AU#/:AW#/:AR# answer or persist (blind here), and
//     whether a mount whose other interface is active hears :AU#/:AW# (it does here).
//   - The tracking state after :MA# (unchanged here), the :Ck# shift of the CG3 offset (set_sync_cg3_shift(), 0 by
//     default), the :CT# temperature sign (unsigned here), :GY#/:CP#/:Cv# formats, and :CY#/:CG3# off the RST-135.
//   - :SG# moves the reported local time and keeps UTC; the mount's own choice is unknown. Fractional UTC offsets are
//     not modelled.
//
// Threads: the TCP server's handler threads or the pty reader call respond(); a scheduler thread writes the late
// replies and acks and the delayed frames. All are joined in the destructor. The mount's state is under one mutex,
// a leaf apart from the model's own mutex (and the task clock's, through the model) taken under it; it is never held
// while writing to a transport. Real-time knobs (latency, delays) model the transport, never a driver timer.

#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/rainbowastro/rainbowastro_protocol_wrapper.h>
#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <functional>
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
#include "fake_pty_write.h"

namespace alpacacore::test {

/// The setup of a FakeRainbowAstroMount (outside the class, so it can be a default argument).
struct FakeRainbowAstroOptions {
    enum class Transport { Tcp, Serial };
    Transport transport = Transport::Tcp;
    /// The :AV# reply, yymmdd. 260319 is the latest on the vendor site; 220406 is the one seen on hardware [H].
    int firmware = 260319;
    /// RST series (RST-135 ... MC700GEII): :GH#, :CT# and :Ch# answer. Off: the MC200GE-MC1300GE group.
    bool rst_series = true;
    /// The handset has this transport's interface active (Menu/Communication). Off: silent until :AU# (serial) or
    /// :AW# (TCP).
    bool interface_active = true;
    /// The handset speaks the Rainbow protocol. Off (LX200 mode): silent until :AR#.
    bool rainbow_protocol = true;
};

class FakeRainbowAstroMount {
public:
    using Options = FakeRainbowAstroOptions;
    using Transport = FakeRainbowAstroOptions::Transport;
    using Axis = FakeMountMotionModel::Axis;
    using SteadyClock = std::chrono::steady_clock;

    /// How the :Sr/:Sd ack goes out: a bare '1' (after set_ack_latency()), held and glued to the front of the next
    /// frame, never, or a lone '0' (TODO(rainbowastro-hw): whether the mount ever refuses with '0').
    enum class AckMode { Loose, Glued, Missing, Zero };
    /// Where a queued MM/CH frame goes relative to the next reply.
    enum class EventPlacement { BeforeReply, AfterReply, InPlaceOfReply };

    struct PresetWrite {
        int slot = 0;
        std::string text;  ///< the payload after '=' as written ("0.5", "0020")
    };

    /// The protocol PDF 200629 gate: per-axis stops, :CU1-3/:Cu1-3=, the clock commands and :CN need 200625.
    static constexpr int kProtocolFirmwareGate = 200625;
    /// :CL# needs 190322 (RST-protocol.md section 3).
    static constexpr int kSlewQueryFirmware = 190322;
    /// The vendor's 1x sidereal, 15"/s (RST-protocol.md section 6). TODO(rainbowastro-hw): 15.041"/s?
    static constexpr double kVendorSiderealDegPerSec = 15.0 / 3600.0;
    static constexpr std::chrono::milliseconds kDefaultAckLatency{2};
    /// A command this soon after a :Sr/:Sd whose ack is not out yet was written without waiting for it.
    static constexpr std::chrono::milliseconds kBackToBackWindow{5};
    /// InPlaceOfReply: the reply follows the event frame this much later.
    static constexpr std::chrono::milliseconds kInPlaceReplyGap{5};
    /// A partial command longer than this without '#' is junk.
    static constexpr std::size_t kMaxCommandLen = 64;

    /// A unit-case mount: the model runs on @p clock (a FakeTaskClock), virtual time 0 being 2026-01-01T00:00:00Z.
    explicit FakeRainbowAstroMount(util::TaskClock& clock, Options options = {})
        : FakeRainbowAstroMount(motion_on(clock), options) {}

    /// A mount whose model is built from @p motion (its own clock: real by default, for the fake ConformU row).
    explicit FakeRainbowAstroMount(FakeMountMotionModel::Config motion, Options options = {})
        : options_(options),
          model_(std::move(motion)),
          firmware_(options.firmware),
          rst_series_(options.rst_series),
          interface_active_(options.interface_active),
          rainbow_protocol_(options.rainbow_protocol) {
        if (options_.transport == Transport::Serial) {
            pty_ = std::make_unique<PtyPair>("FakeRainbowAstroMount");
            reader_ = std::thread([this] { run_serial(); });
        } else {
            server_ = std::make_unique<FakeMountServer>([this](const std::string& chunk) {
                thread_local std::string pending;  // one connection per handler thread (fake_mount_server.h)
                return respond_with(pending, chunk);
            });
        }
        // Last: it writes through pty_ / server_, which are set from here on.
        scheduler_ = std::thread([this] { run_scheduler(); });
    }

    ~FakeRainbowAstroMount() {
        stop_.store(true);
        {
            std::lock_guard<std::mutex> lock(sched_mutex_);
            sched_stop_ = true;
        }
        sched_cv_.notify_all();
        if (scheduler_.joinable()) scheduler_.join();
        if (reader_.joinable()) reader_.join();
        server_.reset();  // joins the handler threads, which call respond_with()
    }

    FakeRainbowAstroMount(const FakeRainbowAstroMount&) = delete;
    FakeRainbowAstroMount& operator=(const FakeRainbowAstroMount&) = delete;

    /// The motion setup of the fake ConformU row: the made-up Sydney Opera House site (never a real observing site)
    /// and the CU3 default 1500x (6.25 degrees/s) GoTo, on the real clock.
    static FakeMountMotionModel::Config conformu_motion_config() {
        FakeMountMotionModel::Config config;
        config.latitude_degrees = -33.856784;
        config.longitude_degrees = 151.215297;
        config.slew_deg_per_s = 1500.0 * kVendorSiderealDegPerSec;
        config.cyclic_dec_axis = true;  // a Dec jog goes on through the pole (sky_locked())
        return config;
    }

    /// @p base with its clock bound to @p clock: virtual time zero is @p utc_at_zero. The one home of that binding.
    static FakeMountMotionModel::Config motion_on(util::TaskClock& clock,
                                                  FakeMountMotionModel::Config base = conformu_motion_config(),
                                                  FakeMountMotionModel::TimePoint utc_at_zero = std::chrono::sys_days{
                                                      std::chrono::year{2026} / 1 / 1}) {
        base.clock = [&clock, utc_at_zero] {
            return utc_at_zero + std::chrono::duration_cast<FakeMountMotionModel::TimePoint::duration>(
                                     clock.now().time_since_epoch());
        };
        return base;
    }

    // ---- Transport ----------------------------------------------------------------------------------------------

    Transport transport() const { return options_.transport; }
    bool ok() const { return options_.transport == Transport::Serial ? pty_ != nullptr : server_->ok(); }
    int port() const { return server_ ? server_->port() : 0; }
    std::string slave_path() const { return pty_ ? pty_->slave_path() : std::string{}; }
    int keepalive_fd() const { return pty_ ? pty_->keepalive_fd() : -1; }

    /// The endpoint a wrapper or driver under test connects to (an explicit endpoint, not auto-resolved).
    vendor::rainbowastro::ConnectionInfo connection_info(int response_timeout_ms = 50) const {
        vendor::rainbowastro::ConnectionInfo info;
        if (options_.transport == Transport::Serial) {
            info.type = vendor::rainbowastro::ConnectionType::Serial;
            info.port_path = slave_path();
        } else {
            info.type = vendor::rainbowastro::ConnectionType::Network;
            info.host = "127.0.0.1";
            info.tcp_port = port();
        }
        info.response_timeout_ms = response_timeout_ms;
        return info;
    }

    /// The link drops with positive evidence: a TCP reset (the listener stays up, so a reconnect is served) or a USB
    /// unplug (not reversible).
    void sever_link() {
        if (options_.transport == Transport::Serial) {
            unplug();
        } else {
            (void)server_->drop_connections();
        }
    }
    /// TCP: RST every accepted connection and wait for the handlers to close. False after 2 s.
    bool drop_link() { return server_ ? server_->drop_connections() : false; }
    /// TCP: the next chunk that starts with @p prefix is taken unanswered (and unlogged) and its connection closes.
    void hang_up_on(const std::string& prefix, bool reset = true) {
        if (server_) server_->hang_up_on(prefix, reset);
    }
    /// Serial: a USB unplug while idle. Not reversible.
    void unplug() {
        if (!pty_) return;
        stop_.store(true);
        if (reader_.joinable()) reader_.join();
        unplugged_.store(true);  // before the cut: whoever sees the hangup also sees unplugged()
        pty_->sever();
    }
    /// Serial: the first chunk @p when accepts is recorded, left unanswered, and both pty ends close at once. Runs on
    /// the reader thread. Not reversible.
    void unplug_on(std::function<bool(const std::string& chunk)> when) {
        std::lock_guard<std::mutex> lock(mutex_);
        unplug_on_ = std::move(when);
    }
    bool unplugged() const { return unplugged_.load(); }

    /// The link stays open and nothing is answered or sent (no reply, no ack, no MM/CH): a WiFi drop with no close (a
    /// half-open socket) or a mount gone quiet. Commands are still logged.
    void set_dark(bool on) {
        std::lock_guard<std::mutex> lock(mutex_);
        dark_ = on;
    }

    // ---- The responder ----------------------------------------------------------------------------------------

    /// Bytes from the host in (any split: part of a command, several commands, junk before a ':'), the bytes the
    /// mount writes back at once out. Late and delayed writes go through the transport. For a case that drives the
    /// mount directly; the transports use their own partial-command buffers.
    std::string respond(std::string_view bytes) {
        std::lock_guard<std::mutex> lock(direct_mutex_);
        return respond_with(direct_pending_, bytes);
    }

    // ---- Knobs ----------------------------------------------------------------------------------------------

    void set_firmware(int yymmdd) {
        std::lock_guard<std::mutex> lock(mutex_);
        firmware_ = yymmdd;
    }
    void set_rst_series(bool on) {
        std::lock_guard<std::mutex> lock(mutex_);
        rst_series_ = on;
    }
    /// The handset's interface and protocol selection (Options); :AU#/:AW#/:AR# change them as the wire does.
    void set_interface_active(bool on) {
        std::lock_guard<std::mutex> lock(mutex_);
        interface_active_ = on;
    }
    void set_rainbow_protocol(bool on) {
        std::lock_guard<std::mutex> lock(mutex_);
        rainbow_protocol_ = on;
    }

    /// The next @p times :Sr/:Sd acks (negative: every one) go out as @p mode, then Loose again.
    void set_ack_mode(AckMode mode, int times = -1) {
        std::lock_guard<std::mutex> lock(mutex_);
        ack_mode_ = mode;
        ack_mode_times_ = times;
    }
    /// A loose ack goes out this long (real time) after its :Sr/:Sd arrived; 0 writes it with the reply bytes.
    void set_ack_latency(std::chrono::milliseconds latency) {
        std::lock_guard<std::mutex> lock(mutex_);
        ack_latency_ = latency;
    }
    void set_event_placement(EventPlacement placement) {
        std::lock_guard<std::mutex> lock(mutex_);
        placement_ = placement;
    }
    /// A command written while an ack was unread is recorded and then dropped (no effect, no reply).
    void set_drop_command_with_unread_ack(bool on) {
        std::lock_guard<std::mutex> lock(mutex_);
        drop_unread_ack_ = on;
    }

    /// The next @p times commands starting with @p prefix (negative: every one; 0 removes the rule) are logged and
    /// do their work but get no reply: a reply that never arrives ("silent :AH#" is go_silent(":AH#")).
    void go_silent(std::string prefix, int times = -1) { set_rule(std::move(prefix), Rule::Silent, {}, {}, times); }
    /// ... get exactly @p raw_bytes instead of their reply (no '#' added): garbage, an overlong frame, a wrong shape.
    void override_reply(std::string prefix, std::string raw_bytes, int times = -1) {
        set_rule(std::move(prefix), Rule::Override, std::move(raw_bytes), {}, times);
    }
    /// ... get their reply (or ack) @p delay later in real time: a late reply. Queued frames still go out at once.
    void delay_reply(std::string prefix, std::chrono::milliseconds delay, int times = -1) {
        set_rule(std::move(prefix), Rule::Delay, {}, delay, times);
    }
    /// ... get their reply only at release_held(): a reply in flight for as long as the case needs. Queries only; a
    /// blind command or an :Sr/:Sd ack is not affected. The command is logged under the same lock that holds its
    /// reply, so a logged command (commands(), count()) means its reply is held.
    void hold_reply(std::string prefix, int times = 1) { set_rule(std::move(prefix), Rule::Hold, {}, {}, times); }
    /// Writes every held reply now, in the order held (through the scheduler, as a delay_reply() reply). Replies still
    /// held when the fake is destroyed are dropped.
    void release_held() {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto now = SteadyClock::now();
        for (auto& reply : held_replies_) schedule_locked(now, std::move(reply), Scheduled::Frame);
        held_replies_.clear();
    }

    /// A target below @p lower or above @p upper degrees of altitude is refused with :MML#/:MMU# (the handset limits).
    void set_altitude_limits(double lower, double upper) {
        std::lock_guard<std::mutex> lock(mutex_);
        lower_limit_ = lower;
        upper_limit_ = upper;
    }
    /// Off: a GoTo that lands sends no :MM0# (a lost frame); :CL# still goes 1 -> 0.
    void set_send_goto_end(bool on) {
        std::lock_guard<std::mutex> lock(mutex_);
        send_goto_end_ = on;
    }
    /// Off: a home search that ends sends no CH frame (only :AH# 0 and :GH# tell).
    void set_send_home_end(bool on) {
        std::lock_guard<std::mutex> lock(mutex_);
        send_home_end_ = on;
    }
    /// On: a GoTo to where the mount already is sends no MM and :CL# never reads 1 (TODO(rainbowastro-hw) H.8).
    void set_zero_length_goto_silent(bool on) {
        std::lock_guard<std::mutex> lock(mutex_);
        zero_length_goto_silent_ = on;
    }
    /// A :MS#/:MA# GoTo starts moving (and :CL# reads 1) this long after it arrived, on the model's clock: the
    /// controller's start latency (RST-protocol.md section 5: a :CL# read just after :MS# can still read CL0). 0 (the
    /// default) starts it at once.
    void set_goto_start_delay(std::chrono::milliseconds delay) {
        std::lock_guard<std::mutex> lock(mutex_);
        goto_start_delay_ = delay;
    }
    /// On: the SynScan hand controller echo ("K" + byte, sent outside any ':' command) is answered with the byte and
    /// '#', as a SynScan handset on this port would; the auto-detect echo guard then skips the port.
    void set_answer_synscan_echo(bool on) {
        std::lock_guard<std::mutex> lock(mutex_);
        answer_synscan_echo_ = on;
    }
    /// :CL# answers this whatever runs; nullopt restores the modelled answer.
    void set_cl_override(std::optional<bool> value) {
        std::lock_guard<std::mutex> lock(mutex_);
        cl_override_ = value;
    }
    /// Off: a :Q# that cancels a GoTo sends no :MME#. On by default ([H]).
    void set_stop_sends_mme(bool on) {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_sends_mme_ = on;
    }
    /// The :MME# of a cancelled GoTo goes out this long (real time) after the :Q#; 0 sends it at once.
    void set_stop_event_delay(std::chrono::milliseconds delay) {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_event_delay_ = delay;
    }
    /// How the next home searches end: 'O' (letter, found), '0' (digit, RA failed), '<' (Dec failed).
    void set_home_outcome(char code) {
        std::lock_guard<std::mutex> lock(mutex_);
        home_outcome_ = code;
    }
    void set_axis_stop_drops_tracking(bool on) {
        std::lock_guard<std::mutex> lock(mutex_);
        axis_stop_drops_tracking_ = on;
    }
    void set_global_stop_drops_tracking(bool on) {
        std::lock_guard<std::mutex> lock(mutex_);
        global_stop_drops_tracking_ = on;
    }
    /// On: every :Ct<x># is echoed as :CT<x># (RST-protocol.md section 6, "maybe an echo").
    void set_tracking_echo(bool on) {
        std::lock_guard<std::mutex> lock(mutex_);
        tracking_echo_ = on;
    }
    /// The :CG3# Dec-axis offset; :CY#'s Dec-axis angle carries it.
    void set_dec_axis_offset(double degrees) {
        std::lock_guard<std::mutex> lock(mutex_);
        cg3_offset_ = degrees;
    }
    /// The pier side :CY# reports and the Dec motor sense follow (0 pierEast, 1 pierWest), in place of the model's
    /// hour-angle side: a mount that tracked past the meridian and kept its side (counterweight up). nullopt: the
    /// model's side.
    void set_pier_side_override(std::optional<int> side) {
        std::lock_guard<std::mutex> lock(mutex_);
        pier_side_override_ = side;
        retime_jogs_locked();
    }
    /// Each :Ck# moves the CG3 offset by this much (the V2.0.10 changelog: a sync shifts it).
    void set_sync_cg3_shift(double degrees) {
        std::lock_guard<std::mutex> lock(mutex_);
        sync_cg3_shift_ = degrees;
    }
    void set_temperatures(double board, double ra, double dec) {
        std::lock_guard<std::mutex> lock(mutex_);
        temperatures_[0] = board;
        temperatures_[1] = ra;
        temperatures_[2] = dec;
    }
    /// The mount's UTC offset, east-positive hours (:GG# answers the inverted sign).
    void set_utc_offset_east_hours(int hours) {
        std::lock_guard<std::mutex> lock(mutex_);
        utc_offset_east_ = hours;
    }
    /// Sets a preset register without recording a write (the value the handset holds at power-on).
    void set_preset(int slot, double times_sidereal) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (slot >= 0 && slot < 4) preset_[slot] = times_sidereal;
        retime_jogs_locked();
    }
    /// :Ct?# answers CT<code>: 0 sidereal, 1 solar, 2 lunar, 3 user.
    void set_tracking_rate_code(int code) {
        std::lock_guard<std::mutex> lock(mutex_);
        rate_code_ = code;
    }
    void set_tracking(bool on) { motion().set_tracking(on); }
    void set_position(double ra_hours, double dec_degrees) { motion().set_position(ra_hours, dec_degrees); }

    // ---- Unsolicited frames and scripted completion ----------------------------------------------------------

    enum class When { NextReply, Now };
    /// Sends @p frame (":MME#", ":CHO#", ...) in front of the next reply (EventPlacement applies) or now. Held
    /// glued acks go in front of it.
    void inject(const std::string& frame, When when = When::NextReply) {
        std::string now_bytes;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (when == When::NextReply) {
                events_ += frame;
                return;
            }
            if (dark_) return;
            now_bytes = take_held_acks_locked() + frame;
        }
        write_out(now_bytes);
    }
    /// Sends @p frame @p delay from now (real time).
    void inject_after(const std::string& frame, std::chrono::milliseconds delay) {
        schedule(SteadyClock::now() + delay, frame, Scheduled::Frame);
    }
    /// Writes @p bytes as they are, now, whatever the knobs (garbage, a torn frame, a stray '1').
    void inject_raw(const std::string& bytes) { write_out(bytes); }

    /// The running GoTo lands now: the model is put on its target, and :MM0# goes out in front of the next reply.
    void land_goto_now() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!goto_active_) return;
        model_.stop();
        if (goto_equatorial_) {
            model_.set_position(target_ra_, target_dec_);
        } else {
            const auto axes = axes_for_alt_az_locked(target_alt_, target_az_);
            model_.set_position(model_.lst_hours() - axes.hour_angle_hours, axes.dec_degrees);
        }
    }
    /// The running GoTo ends where it is with :MM<code># ('E' a hand-controller cancel, 'L'/'U' a limit) in front
    /// of the next reply.
    void end_goto_with(char code) {
        std::lock_guard<std::mutex> lock(mutex_);
        model_.stop();
        goto_active_ = false;
        events_ += std::string(":MM") + code + "#";
    }
    /// The running home search ends where it is with :CH<code># in front of the next reply; :GH# reports @p code.
    void end_home_with(char code) {
        std::lock_guard<std::mutex> lock(mutex_);
        model_.stop();
        home_active_ = false;
        home_result_ = code;
        events_ += std::string(":CH") + code + "#";
    }

    // ---- State ------------------------------------------------------------------------------------------------

    // Over TCP, these readers, motion(), commands() and count() first wait until the fake has every command the driver
    // sent: the driver does not wait for a blind command (":Q#", ":CtM#"), so on a busy host it goes on before the
    // fake reads it.
    FakeMountMotionModel& motion() {
        wait_received();
        return model_;
    }
    int firmware() const {
        const auto lock = state_lock();
        return firmware_;
    }
    /// The sky position :GR#/:GD# report: motion()'s own, but for a Dec jog that went through a pole.
    std::pair<double, double> sky_position() const {
        const auto lock = state_lock();
        const Sky sky = sky_locked();
        return {sky.ra_hours, sky.dec_degrees};
    }
    bool tracking() const {
        wait_received();
        return model_.tracking();
    }
    int tracking_rate_code() const {
        const auto lock = state_lock();
        return rate_code_;
    }
    /// The slot the last :R<x># selected (Max until one arrives).
    int selected_rate_slot() const {
        const auto lock = state_lock();
        return selected_slot_;
    }
    double preset(int slot) const {
        const auto lock = state_lock();
        return slot >= 0 && slot < 4 ? preset_[slot] : 0.0;
    }
    std::vector<PresetWrite> preset_writes() const {
        const auto lock = state_lock();
        return preset_writes_;
    }
    /// +1, -1 or 0: the jog running on @p axis (:Me/:Ms +, :Mw/:Mn -).
    int jog_direction(Axis axis) const {
        const auto lock = state_lock();
        return jog_dir_[index(axis)];
    }
    /// The wire-signed rate the jog on @p axis runs at now, degrees per second (0 when none): + for :Me#/:Ms#. On Dec
    /// the sky sense depends on the pier side; motion().dec_degrees() is the sky result.
    double jog_rate_deg_per_s(Axis axis) const {
        const auto lock = state_lock();
        return jog_dir_[index(axis)] * selected_rate_deg_per_s_locked();
    }
    /// A :MS#/:MA# GoTo is in flight (what :CL# reports).
    bool goto_active() {
        const auto lock = state_lock();
        update_motion_locked();
        return goto_active_;
    }
    bool homing() {
        const auto lock = state_lock();
        update_motion_locked();
        return home_active_;
    }
    /// The last :Sr/:Sd target (hours, degrees).
    std::pair<double, double> target_equatorial() const {
        const auto lock = state_lock();
        return {target_ra_, target_dec_};
    }
    /// The last :Sa/:Sz target (altitude, azimuth degrees).
    std::pair<double, double> target_horizontal() const {
        const auto lock = state_lock();
        return {target_alt_, target_az_};
    }
    int utc_offset_east_hours() const {
        const auto lock = state_lock();
        return utc_offset_east_;
    }

    /// Every complete command received, '#' included, in order (also while dark, silent or dropped).
    std::vector<std::string> commands() const {
        const auto lock = state_lock();
        return log_;
    }
    int count(const std::string& prefix) const {
        const auto lock = state_lock();
        return static_cast<int>(
            std::count_if(log_.begin(), log_.end(), [&](const std::string& c) { return c.rfind(prefix, 0) == 0; }));
    }
    /// Waits (real time) until @p n commands starting with @p prefix have arrived.
    bool wait_for_count(const std::string& prefix, int n, std::chrono::milliseconds real_timeout) const {
        const auto deadline = SteadyClock::now() + real_timeout;
        while (count(prefix) < n) {
            if (SteadyClock::now() >= deadline) return false;
            std::this_thread::sleep_for(std::chrono::milliseconds(2));  // real time: another thread's writes
        }
        return true;
    }
    /// Waits (real time) until the scheduler has written @p n delayed frames (a delayed :MME#, inject_after(), a
    /// delay_reply() reply), so a case knows a late frame is on the wire before it steps the clock.
    bool wait_for_scheduled_frames(int n, std::chrono::milliseconds real_timeout) const {
        const auto deadline = SteadyClock::now() + real_timeout;
        while (scheduled_frames_written_.load() < n) {
            if (SteadyClock::now() >= deadline) return false;
            std::this_thread::sleep_for(std::chrono::milliseconds(2));  // real time: the scheduler thread's write
        }
        return true;
    }
    /// Bytes received outside any command (before a ':', or a partial command past kMaxCommandLen).
    std::string junk() const {
        const auto lock = state_lock();
        return junk_;
    }
    /// The driver-side protocol errors this fake saw (see the file comment). Every link and motion case asserts it
    /// is empty.
    std::vector<std::string> protocol_violations() const {
        const auto lock = state_lock();
        return violations_;
    }

private:
    void wait_received() const {
        if (server_) static_cast<void>(server_->wait_received());
    }
    std::unique_lock<std::mutex> state_lock() const {
        wait_received();
        return std::unique_lock<std::mutex>(mutex_);
    }

    struct Rule {
        enum Kind { Silent, Override, Delay, Hold };
        std::string prefix;
        Kind kind = Silent;
        std::string bytes;
        std::chrono::milliseconds delay{0};
        int times = -1;
    };
    struct Scheduled {
        enum Kind { Frame, Ack };  // a Frame takes the held glued acks in front of it when it goes out
        SteadyClock::time_point due;
        std::string bytes;
        Kind kind = Frame;
    };
    /// What one command makes the mount write.
    struct Answer {
        std::string reply;        ///< a ":..#" frame, or empty (blind)
        bool ack = false;         ///< the :Sr/:Sd ack is owed
        std::string unsolicited;  ///< frames the command makes the mount send at once (:MML#, :MME#)
        std::chrono::milliseconds unsolicited_delay{0};
    };

    static std::size_t index(Axis axis) { return static_cast<std::size_t>(axis); }

    // ---- framing ----

    std::string respond_with(std::string& pending, std::string_view bytes) {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto now = SteadyClock::now();
        pending.append(bytes.data(), bytes.size());
        std::string out;
        bool inline_ack_in_read = false;  // an ack went out with this read's reply bytes
        for (;;) {
            const auto colon = pending.find(':');
            if (colon == std::string::npos) {
                out += note_junk_locked(pending);
                pending.clear();
                break;
            }
            if (colon > 0) {
                out += note_junk_locked(pending.substr(0, colon));
                pending.erase(0, colon);
            }
            const auto end = pending.find('#');
            if (end == std::string::npos) {
                if (pending.size() > kMaxCommandLen) {
                    junk_ += pending;
                    pending.clear();
                }
                break;
            }
            const std::string command = pending.substr(0, end + 1);
            pending.erase(0, end + 1);
            log_.push_back(command);
            if (dark_) continue;
            if (inline_ack_in_read || (acks_unsent_ > 0 && now < ack_window_end_)) {
                violations_.push_back(command + " was written before the :Sr/:Sd ack could be read");
                if (drop_unread_ack_) continue;
            }
            out += handle_locked(command, now, inline_ack_in_read);
        }
        return out;
    }

    // Bytes outside any command are junk; a SynScan echo ("K" + byte) among them is answered when the knob is on.
    std::string note_junk_locked(const std::string& bytes) {
        junk_ += bytes;
        std::string echo;
        if (!answer_synscan_echo_) return echo;
        for (std::size_t i = 0; i + 1 < bytes.size(); ++i) {
            if (bytes[i] == 'K') echo += std::string(1, bytes[i + 1]) + "#";
        }
        return echo;
    }

    void set_rule(std::string prefix, Rule::Kind kind, std::string bytes, std::chrono::milliseconds delay, int times) {
        std::lock_guard<std::mutex> lock(mutex_);
        std::erase_if(rules_, [&](const Rule& rule) { return rule.prefix == prefix; });
        if (times != 0) rules_.push_back({std::move(prefix), kind, std::move(bytes), delay, times});
    }

    std::optional<Rule> take_rule_locked(const std::string& command) {
        for (auto it = rules_.begin(); it != rules_.end(); ++it) {
            if (command.rfind(it->prefix, 0) != 0) continue;
            Rule rule = *it;
            if (it->times > 0 && --it->times == 0) rules_.erase(it);
            return rule;
        }
        return std::nullopt;
    }

    std::string take_held_acks_locked() {
        std::string held;
        held.swap(held_acks_);
        return held;
    }

    std::string handle_locked(const std::string& command, SteadyClock::time_point now, bool& inline_ack) {
        update_motion_locked();
        const std::optional<Rule> rule = take_rule_locked(command);
        const Answer answer = answer_locked(command);
        std::string out;
        if (!answer.unsolicited.empty()) {
            if (answer.unsolicited_delay.count() > 0) {
                schedule_locked(now + answer.unsolicited_delay, answer.unsolicited, Scheduled::Frame);
            } else {
                out += take_held_acks_locked() + answer.unsolicited;
            }
        }
        if (rule && rule->kind == Rule::Silent) return out;
        if (rule && rule->kind == Rule::Override) return out + rule->bytes;
        const bool delayed = rule && rule->kind == Rule::Delay;
        if (answer.ack) return out + ack_locked(now, delayed ? rule->delay : ack_latency_, delayed, inline_ack);
        if (answer.reply.empty()) return out;
        std::string events;
        events.swap(events_);
        const std::string held = take_held_acks_locked();
        if (rule && rule->kind == Rule::Hold) {
            held_replies_.push_back(answer.reply);
            return out + held + events;
        }
        if (delayed) {
            schedule_locked(now + rule->delay, answer.reply, Scheduled::Frame);
            return out + held + events;
        }
        switch (placement_) {
            case EventPlacement::AfterReply:
                return out + held + answer.reply + events;
            case EventPlacement::InPlaceOfReply:
                if (events.empty()) return out + held + answer.reply;
                schedule_locked(now + kInPlaceReplyGap, answer.reply, Scheduled::Frame);
                return out + held + events;
            case EventPlacement::BeforeReply:
                break;
        }
        return out + held + events + answer.reply;
    }

    std::string ack_locked(SteadyClock::time_point now, std::chrono::milliseconds latency, bool withheld,
                           bool& inline_ack) {
        AckMode mode = ack_mode_;
        if (ack_mode_times_ > 0 && --ack_mode_times_ == 0) ack_mode_ = AckMode::Loose;
        switch (mode) {
            case AckMode::Missing:
                return {};
            case AckMode::Zero:
                inline_ack = true;
                return "0";
            case AckMode::Glued:
                held_acks_ += '1';
                return {};
            case AckMode::Loose:
                break;
        }
        if (latency.count() <= 0) {
            inline_ack = true;
            return "1";
        }
        if (!withheld) {  // a delay_reply() late ack is the knob's doing, never the host's violation
            ++acks_unsent_;
            ack_window_end_ = std::max(ack_window_end_, now + std::min(latency, kBackToBackWindow));
        }
        schedule_locked(now + latency, "1", withheld ? Scheduled::Frame : Scheduled::Ack);
        return {};
    }

    // ---- transport writes ----

    void write_out(const std::string& bytes) {
        if (bytes.empty()) return;
        if (pty_) {
            std::lock_guard<std::mutex> lock(write_mutex_);
            (void)pty_write_bounded(pty_->master_fd(), bytes, stop_);
        } else if (server_) {
            server_->push(bytes);
        }
    }

    void schedule(SteadyClock::time_point due, std::string bytes, Scheduled::Kind kind) {
        {
            std::lock_guard<std::mutex> lock(sched_mutex_);
            sched_.push_back({due, std::move(bytes), kind});
        }
        sched_cv_.notify_all();
    }
    // Under mutex_: sched_mutex_ nests under it; the scheduler never holds sched_mutex_ while taking mutex_.
    void schedule_locked(SteadyClock::time_point due, std::string bytes, Scheduled::Kind kind) {
        schedule(due, std::move(bytes), kind);
    }

    void run_scheduler() {
        std::unique_lock<std::mutex> lock(sched_mutex_);
        while (!sched_stop_) {
            if (sched_.empty()) {
                sched_cv_.wait(lock, [this] { return sched_stop_ || !sched_.empty(); });
                continue;
            }
            const auto next = std::min_element(sched_.begin(), sched_.end(),
                                               [](const Scheduled& a, const Scheduled& b) { return a.due < b.due; });
            if (next->due > SteadyClock::now()) {
                // A copy: wait_until() reads its deadline again after it wakes, and a schedule() while it waited may
                // have reallocated sched_ under `next`.
                const SteadyClock::time_point due = next->due;
                sched_cv_.wait_until(lock, due);
                continue;
            }
            Scheduled item = std::move(*next);
            sched_.erase(next);
            lock.unlock();
            std::string bytes;
            {
                std::lock_guard<std::mutex> state(mutex_);
                if (item.kind == Scheduled::Ack && acks_unsent_ > 0) --acks_unsent_;
                if (!dark_)
                    bytes = (item.kind == Scheduled::Frame ? take_held_acks_locked() : std::string{}) + item.bytes;
            }
            write_out(bytes);
            if (item.kind == Scheduled::Frame && !bytes.empty()) scheduled_frames_written_.fetch_add(1);
            lock.lock();
        }
    }

    void run_serial() {
        std::string pending;
        char buf[256];
        while (!stop_.load()) {
            const int fd = pty_->master_fd();
            if (fd < 0) return;
            struct pollfd pfd {};
            pfd.fd = fd;
            pfd.events = POLLIN;
            if (::poll(&pfd, 1, 20) <= 0) continue;  // 20 ms slices, so stop_ is honoured promptly
            const ssize_t n = ::read(fd, buf, sizeof(buf));
            if (n <= 0) {
                std::this_thread::sleep_for(std::chrono::milliseconds(5));  // EIO: no slave open right now
                continue;
            }
            const std::string chunk(buf, static_cast<std::size_t>(n));
            std::function<bool(const std::string&)> pull;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                pull = unplug_on_;
            }
            if (pull && pull(chunk)) {
                (void)respond_with(pending, chunk);  // recorded; the reply never goes out
                unplugged_.store(true);
                pty_->sever();
                return;
            }
            const std::string reply = respond_with(pending, chunk);
            if (!reply.empty()) {
                std::lock_guard<std::mutex> lock(write_mutex_);
                (void)pty_write_bounded(pty_->master_fd(), reply, stop_);
            }
        }
    }

    // ---- formats (RST-protocol.md section 4; the shapes [H] marks are from RST-135 fw 220406 traffic) ----

    static std::string frame(const std::string& prefix_and_payload) { return ":" + prefix_and_payload + "#"; }

    static std::string hms_tenths(double hours) {  // "HH:MM:SS.S"
        long long tenths = std::llround(std::fmod(std::fmod(hours, 24.0) + 24.0, 24.0) * 36000.0) % 864000LL;
        char buf[24];
        std::snprintf(buf, sizeof(buf), "%02lld:%02lld:%02lld.%lld", tenths / 36000, (tenths / 600) % 60,
                      (tenths / 10) % 60, tenths % 10);
        return buf;
    }
    static std::string dms_tenths(double degrees) {  // "sDD*MM'SS.S"
        const long long tenths = std::llround(std::fabs(degrees) * 36000.0);
        char buf[96];
        std::snprintf(buf, sizeof(buf), "%c%02lld*%02lld'%02lld.%lld", degrees < 0.0 && tenths > 0 ? '-' : '+',
                      tenths / 36000, (tenths / 600) % 60, (tenths / 10) % 60, tenths % 10);
        return buf;
    }
    static std::string azimuth_tenths(double degrees) {  // "DDD*MM'SS.S", unsigned
        const long long tenths =
            std::llround(std::fmod(std::fmod(degrees, 360.0) + 360.0, 360.0) * 36000.0) % (360LL * 36000);
        char buf[24];
        std::snprintf(buf, sizeof(buf), "%03lld*%02lld'%02lld.%lld", tenths / 36000, (tenths / 600) % 60,
                      (tenths / 10) % 60, tenths % 10);
        return buf;
    }
    static std::string dms_whole(double degrees, int degree_digits) {  // "sDD*MM'SS" / "sDDD*MM'SS"
        const long long seconds = std::llround(std::fabs(degrees) * 3600.0);
        char buf[24];
        std::snprintf(buf, sizeof(buf), "%c%0*lld*%02lld'%02lld", degrees < 0.0 && seconds > 0 ? '-' : '+',
                      degree_digits, seconds / 3600, (seconds / 60) % 60, seconds % 60);
        return buf;
    }
    static std::string one_decimal(double value) {
        char buf[32];
        std::snprintf(buf, sizeof(buf), "%.1f", value);
        return buf;
    }

    // ---- strict parsers of what the host sends (a shape the mount would not take is a violation) ----

    static bool digits_at(const std::string& s, std::size_t pos, std::size_t n) {
        if (pos + n > s.size()) return false;
        for (std::size_t i = pos; i < pos + n; ++i) {
            if (s[i] < '0' || s[i] > '9') return false;
        }
        return true;
    }
    static int number_at(const std::string& s, std::size_t pos, std::size_t n) {
        return std::atoi(s.substr(pos, n).c_str());
    }
    // "HH:MM:SS.S"
    static std::optional<double> parse_hms_tenths(const std::string& p) {
        if (p.size() != 10 || !digits_at(p, 0, 2) || p[2] != ':' || !digits_at(p, 3, 2) || p[5] != ':' ||
            !digits_at(p, 6, 2) || p[8] != '.' || !digits_at(p, 9, 1)) {
            return std::nullopt;
        }
        const int h = number_at(p, 0, 2), m = number_at(p, 3, 2), s = number_at(p, 6, 2);
        if (h > 23 || m > 59 || s > 59) return std::nullopt;
        return h + m / 60.0 + (s + number_at(p, 9, 1) / 10.0) / 3600.0;
    }
    // "sDD*MM:SS.S" (signed, the ':' form [D][H]) or "DDD*MM:SS.S" (unsigned azimuth)
    static std::optional<double> parse_target_dms(const std::string& p, bool sign, std::size_t degree_digits) {
        const std::size_t d0 = sign ? 1 : 0;
        const std::size_t m0 = d0 + degree_digits + 1;
        if (p.size() != m0 + 7 || (sign && p[0] != '+' && p[0] != '-') || !digits_at(p, d0, degree_digits) ||
            p[m0 - 1] != '*' || !digits_at(p, m0, 2) || p[m0 + 2] != ':' || !digits_at(p, m0 + 3, 2) ||
            p[m0 + 5] != '.' || !digits_at(p, m0 + 6, 1)) {
            return std::nullopt;
        }
        const int m = number_at(p, m0, 2), s = number_at(p, m0 + 3, 2);
        if (m > 59 || s > 59) return std::nullopt;
        const double value = number_at(p, d0, degree_digits) + m / 60.0 + (s + number_at(p, m0 + 6, 1) / 10.0) / 3600.0;
        return sign && p[0] == '-' ? -value : value;
    }
    // "sDD*MM'SS" / "sDDD*MM'SS" (:St, :Sg)
    static std::optional<double> parse_site_dms(const std::string& p, std::size_t degree_digits) {
        const std::size_t m0 = 1 + degree_digits + 1;
        if (p.size() != m0 + 5 || (p[0] != '+' && p[0] != '-') || !digits_at(p, 1, degree_digits) || p[m0 - 1] != '*' ||
            !digits_at(p, m0, 2) || p[m0 + 2] != '\'' || !digits_at(p, m0 + 3, 2)) {
            return std::nullopt;
        }
        const int m = number_at(p, m0, 2), s = number_at(p, m0 + 3, 2);
        if (m > 59 || s > 59) return std::nullopt;
        const double value = number_at(p, 1, degree_digits) + m / 60.0 + s / 3600.0;
        return p[0] == '-' ? -value : value;
    }

    // ---- motion ----

    // What the mount reports: the model's Dec is the axis's own, past +-90 once a jog went through a pole. There the
    // sky Dec is folded back and the RA is the other half of the hour circle; the wire sense and :CY# need no change.
    // TODO(rainbowastro-hw): that the mount reports it so (RST-protocol.md section 9 items 16 and 17).
    struct Sky {
        double ra_hours = 0.0;
        double dec_degrees = 0.0;
    };
    Sky sky_locked() const {
        const auto s = model_.state();
        if (std::fabs(s.dec_degrees) <= 90.0) return {s.ra_hours, s.dec_degrees};
        return {std::fmod(s.ra_hours + 12.0, 24.0), std::copysign(180.0, s.dec_degrees) - s.dec_degrees};
    }

    double selected_rate_deg_per_s_locked() const { return preset_[selected_slot_] * kVendorSiderealDegPerSec; }

    int pier_side_locked() const { return pier_side_override_.value_or(model_.state().pier_side); }
    // :Ms# (jog_dir_ +1) drives the :CY#-less-CG3 angle down on both sides: Dec rises on pierWest, falls on pierEast.
    int dec_sky_sense_locked() const { return pier_side_locked() == 1 ? +1 : -1; }
    // The model's signed sky rate for a wire-signed jog on @p axis (RA is the same on both sides).
    double sky_jog_rate_locked(std::size_t axis) const {
        const int sense = axis == 1 ? dec_sky_sense_locked() : 1;
        return jog_dir_[axis] * sense * selected_rate_deg_per_s_locked();
    }

    void retime_jogs_locked() {
        for (std::size_t axis = 0; axis < 2; ++axis) {
            if (jog_dir_[axis] != 0) {
                model_.move_axis(static_cast<Axis>(axis), sky_jog_rate_locked(axis));
            }
        }
    }

    // A GoTo or home search that ended on the model's clock since the last command queues its frame.
    void update_motion_locked() {
        if (pending_goto_ && model_.now() >= pending_goto_->due) {
            const bool equatorial = pending_goto_->equatorial;
            pending_goto_.reset();
            begin_goto_locked(equatorial);
        }
        if (!goto_active_ && !home_active_) return;
        if (model_.slewing()) return;
        if (goto_active_) {
            goto_active_ = false;
            if (send_goto_end_) events_ += ":MM0#";
        }
        if (home_active_) {
            home_active_ = false;
            home_result_ = home_outcome_;
            if (send_home_end_) events_ += std::string(":CH") + home_outcome_ + "#";
        }
    }

    // Alt/az to the mechanical (hour angle, Dec) it names at this site: the same rotation as the model's az formula.
    FakeMountMotionModel::AxisPosition axes_for_alt_az_locked(double altitude, double azimuth) const {
        constexpr double kRad = 3.14159265358979323846 / 180.0;
        const double lat = model_.site_latitude_degrees() * kRad;
        const double alt = altitude * kRad;
        const double az = azimuth * kRad;
        const double sin_dec = std::sin(alt) * std::sin(lat) + std::cos(alt) * std::cos(lat) * std::cos(az);
        const double dec = std::asin(std::clamp(sin_dec, -1.0, 1.0));
        const double ha = std::atan2(-std::sin(az) * std::cos(alt),
                                     std::sin(alt) * std::cos(lat) - std::cos(alt) * std::sin(lat) * std::cos(az));
        return {ha / kRad / 15.0, dec / kRad};
    }

    Answer start_goto_locked(bool equatorial) {
        Answer a;
        const double altitude = equatorial ? model_.altitude_degrees_of(target_ra_, target_dec_) : target_alt_;
        if (altitude < lower_limit_) {
            a.unsolicited = ":MML#";  // TODO(rainbowastro-hw): whether a refused GoTo answers at once (P§9 #8)
            return a;
        }
        if (altitude > upper_limit_) {
            a.unsolicited = ":MMU#";
            return a;
        }
        jog_dir_[0] = jog_dir_[1] = 0;  // the model's GoTo replaces any jog
        home_active_ = false;
        if (goto_start_delay_.count() > 0) {
            goto_active_ = false;  // :CL# reads CL0 until the GoTo starts
            pending_goto_ = PendingGoto{equatorial, model_.now() + goto_start_delay_};
            return a;
        }
        begin_goto_locked(equatorial);
        return a;
    }

    void begin_goto_locked(bool equatorial) {
        goto_equatorial_ = equatorial;
        if (zero_length_goto_silent_ && at_target_locked(equatorial)) {
            goto_active_ = false;  // no MM, and :CL# never reads 1
            return;
        }
        if (equatorial) {
            (void)model_.goto_radec(target_ra_, target_dec_);
        } else {
            model_.goto_axes(axes_for_alt_az_locked(target_alt_, target_az_));
        }
        goto_active_ = true;
    }

    // The mount stands within an arcsecond of the GoTo target already (a zero-length GoTo).
    bool at_target_locked(bool equatorial) const {
        if (equatorial) {
            const Sky sky = sky_locked();
            double dra = std::fabs(sky.ra_hours - target_ra_) * 15.0;
            dra = std::min(dra, 360.0 - dra);
            return dra * 3600.0 < 1.0 && std::fabs(sky.dec_degrees - target_dec_) * 3600.0 < 1.0;
        }
        double daz = std::fabs(model_.azimuth_degrees() - target_az_);
        daz = std::min(daz, 360.0 - daz);
        return daz * 3600.0 < 1.0 && std::fabs(model_.altitude_degrees() - target_alt_) * 3600.0 < 1.0;
    }

    Answer stop_all_locked() {
        Answer a;
        const bool was_goto = goto_active_;
        model_.stop();
        jog_dir_[0] = jog_dir_[1] = 0;
        goto_active_ = false;
        pending_goto_.reset();
        home_active_ = false;  // TODO(rainbowastro-hw): which frame, if any, a :Q# during homing sends
        if (global_stop_drops_tracking_) model_.set_tracking(false);
        if (was_goto && stop_sends_mme_) {
            a.unsolicited = ":MME#";
            a.unsolicited_delay = stop_event_delay_;
        }
        return a;
    }

    // :Qe stops RA+, :Qw RA-, :Qs Dec+, :Qn Dec- (RST-protocol.md section 4): only the jog in that direction.
    void stop_direction_locked(char direction) {
        const std::size_t axis = (direction == 'e' || direction == 'w') ? 0 : 1;
        const int dir = (direction == 'e' || direction == 's') ? 1 : -1;
        if (jog_dir_[axis] == dir) {
            jog_dir_[axis] = 0;
            model_.move_axis(static_cast<Axis>(axis), 0.0);
        }
        if (axis_stop_drops_tracking_) model_.set_tracking(false);
    }

    // :Me RA+, :Mw RA-; :Ms Dec-axis +, :Mn Dec-axis -, whose sky sense depends on the pier side (dec_sky_sense_locked,
    // RST-135 ConformU 2026-12-21).
    void start_jog_locked(char direction) {
        if (goto_active_ || home_active_) return;  // TODO(rainbowastro-hw): what :Mx# does during a GoTo or homing
        const std::size_t axis = (direction == 'e' || direction == 'w') ? 0 : 1;
        jog_dir_[axis] = (direction == 'e' || direction == 's') ? 1 : -1;
        model_.move_axis(static_cast<Axis>(axis), sky_jog_rate_locked(axis));
    }

    // ---- clock: the model's clock plus what :SC#/:SL# moved it by; local = UTC + the east offset ----

    std::time_t mount_utc_locked() const {
        return std::chrono::system_clock::to_time_t(model_.now()) + static_cast<std::time_t>(clock_offset_s_);
    }
    std::tm mount_local_tm_locked() const {
        const std::time_t local = mount_utc_locked() + static_cast<std::time_t>(utc_offset_east_) * 3600;
        std::tm tm{};
        gmtime_r(&local, &tm);
        return tm;
    }
    void write_local_locked(std::tm local) {
        const std::time_t utc = timegm(&local) - static_cast<std::time_t>(utc_offset_east_) * 3600;
        clock_offset_s_ = static_cast<std::int64_t>(utc) -
                          static_cast<std::int64_t>(std::chrono::system_clock::to_time_t(model_.now()));
    }

    void violation(const std::string& text) { violations_.push_back(text); }

    bool gated_locked(const std::string& command) const {
        if (firmware_ >= kProtocolFirmwareGate) return false;
        static const char* const kExact[] = {":Qn#", ":Qs#", ":Qe#", ":Qw#", ":CU1#", ":CU2#", ":CU3#", ":GC#", ":GG#"};
        static const char* const kPrefix[] = {":Cu1=", ":Cu2=", ":Cu3=", ":SC", ":SL", ":SG", ":CN"};
        for (const char* exact : kExact) {
            if (command == exact) return true;
        }
        for (const char* prefix : kPrefix) {
            if (command.rfind(prefix, 0) == 0) return true;
        }
        return false;
    }

    // One command in (with its '#'), what the mount writes for it out. Blind and unknown commands write nothing.
    Answer answer_locked(const std::string& command) {
        auto is = [&](const char* c) { return command == c; };
        auto starts = [&](const char* prefix) { return command.rfind(prefix, 0) == 0; };
        const auto payload = [&](std::size_t skip) { return command.substr(skip, command.size() - skip - 1); };
        auto reply = [](std::string text) {
            Answer a;
            a.reply = frame(text);
            return a;
        };
        const bool serial = options_.transport == Transport::Serial;

        if (is(":SPH#") || is(":SPE#") || is(":CtU#") || is(":AL#") || starts(":Af") || starts(":CN")) {
            violation(command + " must never be sent by the driver");
        }
        // Interface and protocol selection (blind). TODO(rainbowastro-hw): replies and persistence (P§9 #1).
        if (is(":AU#") || is(":AW#")) {
            if (firmware_ >= kProtocolFirmwareGate) interface_active_ = is(":AU#") == serial;
            return {};
        }
        if (!interface_active_) return {};
        if (is(":AR#") || is(":AL#")) {
            if (firmware_ >= kProtocolFirmwareGate) rainbow_protocol_ = is(":AR#");
            return {};
        }
        if (!rainbow_protocol_) return {};  // TODO(rainbowastro-hw): what an LX200-mode mount answers (P§9 #2)
        if (gated_locked(command)) {
            violation(command + " was sent to firmware " + std::to_string(firmware_) + ", older than 200625");
            return {};
        }

        // Identity and position
        if (is(":AV#")) {
            char fw[16];
            std::snprintf(fw, sizeof(fw), "AV%06d", firmware_);
            return reply(fw);
        }
        if (is(":GR#")) return reply("GR" + hms_tenths(sky_locked().ra_hours));
        if (is(":GD#")) return reply("GD" + dms_tenths(sky_locked().dec_degrees));
        if (is(":GA#")) return reply("GA" + dms_tenths(model_.altitude_degrees()));
        if (is(":GZ#")) return reply("GZ" + azimuth_tenths(model_.azimuth_degrees()));
        if (is(":Gt#")) return reply("Gt" + dms_whole(model_.site_latitude_degrees(), 2));
        if (is(":Gg#")) return reply("Gg" + dms_whole(-model_.site_longitude_degrees(), 3));  // West positive
        if (is(":GL#") || is(":GC#")) {
            const std::tm tm = mount_local_tm_locked();
            char buf[48];
            if (is(":GL#")) {
                std::snprintf(buf, sizeof(buf), "%02d:%02d:%02d", tm.tm_hour, tm.tm_min, tm.tm_sec);
            } else {
                std::snprintf(buf, sizeof(buf), "%02d/%02d/%02d", tm.tm_mon + 1, tm.tm_mday, tm.tm_year % 100);
            }
            return reply(std::string(is(":GL#") ? "GL" : "GC") + buf);
        }
        if (is(":GG#")) {
            char buf[16];
            std::snprintf(buf, sizeof(buf), "%+03d", -utc_offset_east_);  // GMT+9 reads -09 [D][H]
            return reply(std::string("GG") + buf);
        }

        // Status and diagnostics
        if (is(":AT#")) return reply(model_.tracking() ? "AT1" : "AT0");
        if (is(":Ct?#")) return reply("CT" + std::to_string(rate_code_));
        if (is(":CL#")) {
            if (firmware_ < kSlewQueryFirmware) return {};
            return reply(cl_override_.value_or(goto_active_) ? "CL1" : "CL0");
        }
        if (is(":AH#")) return reply(home_active_ ? "AH1" : "AH0");
        if (is(":GH#")) return rst_series_ ? reply(std::string("GH") + home_result_) : Answer{};
        if (is(":CY#")) {
            // Mechanical Dec-axis angle: Dec on the east side, 180 - Dec on the west, so (angle - CG3) > 90 is west.
            const auto s = model_.state();
            const double mech = pier_side_locked() == 1 ? 180.0 - s.dec_degrees : s.dec_degrees;
            char buf[32];
            std::snprintf(buf, sizeof(buf), "CY%+07.2f/%+07.2f", mech + cg3_offset_, s.hour_angle_hours * 15.0);
            return reply(buf);
        }
        if (is(":CG3#")) {
            char buf[32];
            std::snprintf(buf, sizeof(buf), "CG3%+09.4f", cg3_offset_);
            return reply(buf);
        }
        if (command.size() == 5 && starts(":CU") && command[3] >= '0' && command[3] <= '3') {
            const int slot = command[3] - '0';
            if (slot == 0) return reply("CU0=" + one_decimal(preset_[0]));
            char buf[16];
            std::snprintf(buf, sizeof(buf), "CU%d=%04ld", slot, std::lround(preset_[slot]));
            return reply(buf);
        }
        if (is(":GY#")) return reply("GYOOOO");
        if (is(":CP#")) return reply("CP35.0|42.5");  // Dec first
        if (is(":CT#")) {
            if (!rst_series_) return {};
            return reply("CT" + one_decimal(temperatures_[0]) + "|" + one_decimal(temperatures_[1]) + "|" +
                         one_decimal(temperatures_[2]));
        }
        if (is(":Cv#")) return reply("Cv12.3");

        // Targets and GoTo
        if (starts(":Sr") || starts(":Sd")) {
            const bool ra = starts(":Sr");
            const auto value = ra ? parse_hms_tenths(payload(3)) : parse_target_dms(payload(3), true, 2);
            if (!value || (!ra && std::fabs(*value) > 90.0)) {
                violation("malformed target " + command);
                return {};
            }
            (ra ? target_ra_ : target_dec_) = *value;
            Answer a;
            a.ack = true;
            return a;
        }
        if (starts(":Sa") || starts(":Sz")) {
            const bool alt = starts(":Sa");
            const auto value = alt ? parse_target_dms(payload(3), true, 2) : parse_target_dms(payload(3), false, 3);
            if (!value || (alt && std::fabs(*value) > 90.0) || (!alt && *value >= 360.0)) {
                violation("malformed target " + command);
                return {};
            }
            (alt ? target_alt_ : target_az_) = *value;
            return {};
        }
        if (is(":MS#")) return start_goto_locked(true);
        if (is(":MA#")) return start_goto_locked(false);
        if (is(":Ch#")) {
            if (!rst_series_) return {};  // TODO(rainbowastro-hw): what :Ch# does on an MC mount (P§9 #12)
            jog_dir_[0] = jog_dir_[1] = 0;
            goto_active_ = false;
            pending_goto_.reset();
            model_.go_home();
            home_active_ = true;
            return {};
        }
        if (starts(":Ck")) {  // "DDD.DDDsDD.DDD": RA in degrees
            const std::string p = payload(3);
            if (p.size() != 14 || !digits_at(p, 0, 3) || p[3] != '.' || !digits_at(p, 4, 3) ||
                (p[7] != '+' && p[7] != '-') || !digits_at(p, 8, 2) || p[10] != '.' || !digits_at(p, 11, 3)) {
                violation("malformed sync " + command);
                return {};
            }
            const double ra_degrees = std::atof(p.substr(0, 7).c_str());
            const double dec = std::atof(p.substr(7).c_str());
            if (ra_degrees >= 360.0 || std::fabs(dec) > 90.0) {
                violation("out-of-range sync " + command);
                return {};
            }
            model_.set_position(ra_degrees / 15.0, dec);
            cg3_offset_ += sync_cg3_shift_;
            return {};
        }

        // Stops, rates and moves (all blind)
        if (is(":Q#")) return stop_all_locked();
        if (command.size() == 4 && command[1] == 'Q' &&
            std::string_view("nsew").find(command[2]) != std::string::npos) {
            stop_direction_locked(command[2]);
            return {};
        }
        if (command.size() == 4 && command[1] == 'R' &&
            std::string_view("GCMS").find(command[2]) != std::string::npos) {
            selected_slot_ = static_cast<int>(std::string_view("GCMS").find(command[2]));
            retime_jogs_locked();
            return {};
        }
        if (command.size() == 4 && command[1] == 'M' &&
            std::string_view("nsew").find(command[2]) != std::string::npos) {
            start_jog_locked(command[2]);
            return {};
        }

        // Tracking and presets
        if (command.size() == 5 && starts(":Ct") && std::string_view("ALRSMU").find(command[3]) != std::string::npos) {
            switch (command[3]) {
                case 'A':
                    model_.set_tracking(true);  // also "unpark" on the wire
                    break;
                case 'L':
                    model_.set_tracking(false);
                    break;
                case 'R':
                    rate_code_ = 0;
                    break;
                case 'S':
                    rate_code_ = 1;
                    break;
                case 'M':
                    rate_code_ = 2;
                    break;
                default:
                    rate_code_ = 3;  // :CtU#, already a violation above
                    break;
            }
            return tracking_echo_ ? reply(std::string("CT") + command[3]) : Answer{};
        }
        if (starts(":Cu")) {
            const std::string p = payload(3);
            const int slot = p.empty() ? -1 : p[0] - '0';
            bool ok = p.size() >= 2 && p[1] == '=' && slot >= 0 && slot <= 3;
            double value = 0.0;
            if (ok && slot == 0) {  // "0=D.D", 0.1 .. 1.0
                ok = p.size() == 5 && digits_at(p, 2, 1) && p[3] == '.' && digits_at(p, 4, 1);
                value = ok ? std::atof(p.c_str() + 2) : 0.0;
                ok = ok && value >= 0.1 - 1e-9 && value <= 1.0 + 1e-9;
            } else if (ok) {  // "N=DDDD", 1 .. 9999
                ok = p.size() == 6 && digits_at(p, 2, 4);
                value = ok ? std::atof(p.c_str() + 2) : 0.0;
                ok = ok && value >= 1.0;
            }
            if (!ok) {
                violation("malformed or out-of-range preset write " + command);
                return {};
            }
            preset_[slot] = value;
            preset_writes_.push_back({slot, p.substr(2)});
            if (slot == selected_slot_) retime_jogs_locked();
            return {};
        }

        // Site and clock (blind)
        if (starts(":St") || starts(":Sg")) {
            const bool lat = starts(":St");
            const auto value = parse_site_dms(payload(3), lat ? 2 : 3);
            if (!value || std::fabs(*value) > (lat ? 90.0 : 180.0)) {
                violation("malformed site " + command);
                return {};
            }
            if (lat) {
                model_.set_site(*value, model_.site_longitude_degrees());
            } else {
                model_.set_site(model_.site_latitude_degrees(), -*value);  // West positive on the wire
            }
            return {};
        }
        if (starts(":SG")) {
            const std::string p = payload(3);
            if (p.size() != 3 || (p[0] != '+' && p[0] != '-') || !digits_at(p, 1, 2) || number_at(p, 1, 2) > 14) {
                violation("malformed UTC offset " + command);
                return {};
            }
            utc_offset_east_ = (p[0] == '-' ? 1 : -1) * number_at(p, 1, 2);  // the wire sign is inverted
            return {};
        }
        if (starts(":SC") || starts(":SL")) {
            const bool date = starts(":SC");
            const std::string p = payload(3);
            const char sep = date ? '/' : ':';
            if (p.size() != 8 || !digits_at(p, 0, 2) || p[2] != sep || !digits_at(p, 3, 2) || p[5] != sep ||
                !digits_at(p, 6, 2)) {
                violation("malformed clock write " + command);
                return {};
            }
            const int a = number_at(p, 0, 2), b = number_at(p, 3, 2), c = number_at(p, 6, 2);
            std::tm tm = mount_local_tm_locked();
            if (date) {
                if (a < 1 || a > 12 || b < 1 || b > 31) {
                    violation("out-of-range date " + command);
                    return {};
                }
                tm.tm_mon = a - 1;
                tm.tm_mday = b;
                tm.tm_year = 100 + c;
            } else {
                if (a > 23 || b > 59 || c > 59) {
                    violation("out-of-range time " + command);
                    return {};
                }
                tm.tm_hour = a;
                tm.tm_min = b;
                tm.tm_sec = c;
            }
            write_local_locked(tm);
            return {};
        }
        return {};  // unknown (or never-send) command: no reply, as a harsher mount
    }

    // ---- members ----

    const Options options_;
    FakeMountMotionModel model_;  // its own mutex is a leaf under mutex_

    mutable std::mutex mutex_;  // the mount's state below
    int firmware_;
    bool rst_series_;
    bool interface_active_;
    bool rainbow_protocol_;
    bool dark_ = false;
    std::vector<std::string> log_;
    std::vector<std::string> violations_;
    std::string junk_;
    std::vector<Rule> rules_;
    AckMode ack_mode_ = AckMode::Loose;
    int ack_mode_times_ = -1;
    std::chrono::milliseconds ack_latency_ = kDefaultAckLatency;
    int acks_unsent_ = 0;  // loose acks scheduled and not yet written
    SteadyClock::time_point ack_window_end_{};
    std::string held_acks_;                  // glued acks waiting for the next frame
    std::vector<std::string> held_replies_;  // hold_reply() replies waiting for release_held()
    bool drop_unread_ack_ = false;
    EventPlacement placement_ = EventPlacement::BeforeReply;
    std::string events_;  // MM/CH frames for the front of the next reply
    double target_ra_ = 0.0, target_dec_ = 0.0, target_alt_ = 0.0, target_az_ = 0.0;
    bool goto_active_ = false;
    bool goto_equatorial_ = true;
    struct PendingGoto {
        bool equatorial = true;
        FakeMountMotionModel::TimePoint due{};
    };
    std::optional<PendingGoto> pending_goto_;  // a GoTo inside its start delay
    std::chrono::milliseconds goto_start_delay_{0};
    bool answer_synscan_echo_ = false;
    bool home_active_ = false;
    char home_result_ = '0';  // :GH# before any search: "not yet"
    char home_outcome_ = 'O';
    double lower_limit_ = 0.0, upper_limit_ = 91.0;
    bool send_goto_end_ = true;
    bool send_home_end_ = true;
    bool zero_length_goto_silent_ = false;
    std::optional<bool> cl_override_;
    bool stop_sends_mme_ = true;
    std::chrono::milliseconds stop_event_delay_{0};
    bool axis_stop_drops_tracking_ = false;
    bool global_stop_drops_tracking_ = false;
    bool tracking_echo_ = false;
    int rate_code_ = 0;
    double preset_[4] = {0.8, 20.0, 100.0, 1500.0};  // :CU0=0.8 :CU1=0020 :CU2=0100 :CU3=1500 [H]
    std::vector<PresetWrite> preset_writes_;
    int selected_slot_ = 3;    // Max until a :R<x># arrives (harsher: an unselected jog runs at the top speed)
    int jog_dir_[2] = {0, 0};  // wire-signed: +1 :Me#/:Ms#, -1 :Mw#/:Mn#
    std::optional<int> pier_side_override_;  // set_pier_side_override()
    double cg3_offset_ = 0.0;
    double sync_cg3_shift_ = 0.0;
    double temperatures_[3] = {21.5, 19.0, 18.5};  // board first, unsigned; '2' first is the CT collision bait
    int utc_offset_east_ = 10;                     // the made-up site's zone; :GG# reads "-10"
    std::int64_t clock_offset_s_ = 0;              // the mount's UTC less the model's, set by :SC#/:SL#
    std::function<bool(const std::string&)> unplug_on_;

    std::mutex direct_mutex_;  // respond()'s partial command; taken before mutex_
    std::string direct_pending_;

    std::mutex write_mutex_;  // one pty write at a time; a leaf

    std::mutex sched_mutex_;  // under mutex_ (schedule_locked); never held while taking mutex_
    std::condition_variable sched_cv_;
    std::vector<Scheduled> sched_;
    bool sched_stop_ = false;

    std::atomic<bool> stop_{false};
    std::atomic<bool> unplugged_{false};
    std::atomic<int> scheduled_frames_written_{0};
    std::unique_ptr<PtyPair> pty_;
    std::unique_ptr<FakeMountServer> server_;
    std::thread scheduler_;
    std::thread reader_;
};

}  // namespace alpacacore::test
