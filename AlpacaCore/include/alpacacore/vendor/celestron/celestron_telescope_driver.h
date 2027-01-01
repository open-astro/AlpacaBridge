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

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/async_operation.h>
#include <alpacacore/util/connection_resolver.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/test_seams.h>
#include <alpacacore/vendor/celestron/celestron_protocol_wrapper.h>

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>

namespace alpacacore::vendor::celestron {

/// Configured geometry of a fork mount, which the handset classifies as Alt-Az
/// although it can sit on a wedge (#860). Auto keeps the nominal Alt-Az answer;
/// German equatorial models ignore the setting.
enum class CelestronAlignmentSetting : std::uint8_t { Auto, AltAz, Equatorial };

std::unique_ptr<TelescopeDriver> create_celestron_telescope(
    int device_number,
    const ConnectionInfo& connection_info);

std::unique_ptr<TelescopeDriver> create_celestron_telescope_with_site(
    int device_number, const ConnectionInfo& connection_info, std::optional<double> site_latitude_deg,
    std::optional<double> site_longitude_deg, std::optional<double> site_elevation_m,
    std::optional<bool> sync_time_on_connect, CelestronAlignmentSetting alignment = CelestronAlignmentSetting::Auto,
    util::TaskClock& clock = util::default_task_clock());

/// What a slew-slot body passes its test hook: reads the body's own stop reason (None, Cancelled or Superseded).
using SlewBodyStopReason = std::function<util::StopReason()>;
using SlewBodyHook = std::function<void(const SlewBodyStopReason&)>;

/// The steps the `slew_body` seam sees: after a dispatch, or a boundary in the async GOTO's completion. The Park body
/// has Dispatched, and ParkTrackingStopped between its tracking stop and AtPark.
enum class SlewBodyStep : std::uint8_t {
    Dispatched,
    BeforeLanding,
    Landed,
    TrackingRestored,
    Measured,
    ParkTrackingStopped,
};
/// The steps the `slewing_read` seam sees: a slew status read, or the blocking slew's final landing read.
enum class SlewingReadStep : std::uint8_t { Status, BlockingLanding };
/// The steps the `failure_stop` seam sees: before a failed motion's stop attempt, before its result is published,
/// before a MoveAxis cap body keeps its outcome, or before the slot of a stop check starts its body. The check of a
/// client's own stop holds the initiator lock there; that of a failed slew or Park body holds no driver lock.
enum class FailureStopStep : std::uint8_t { BeforeSend, BeforePublish, AxisCapPublish, BeforeCheck };

/// The steps of a host clock re-sync (open-astro#2419) a test hook sees. In the body, each with no driver lock held:
/// Decided once it has read the client write generation and before its first time write, Exchange right before each
/// try at the time write's own exchange (its motion check), Written after the write and before its publish, Finished
/// as the body returns, whatever it did. Around it: ClientWriting and ClientWritten just before and after a client
/// UTCDate write's exchange (under transition_mutex_ and the initiator lock; ClientWriting also before a client
/// SiteLatitude or SiteLongitude write), ExitChecked at each pass of set_connected()'s exit with the re-sync gate and
/// transition_mutex_ held (what the hook throws there ends the exit's loop), PulseSent once a PulseGuide's first
/// write is out and before its send gate closes (under the initiator lock only), Gated as set_connected() takes the
/// re-sync gate (with it and transition_mutex_ held), HookBusy when on_host_clock_changed() found the gate held (on the
/// timer thread, no driver lock held).
enum class ClockResyncStep : std::uint8_t {
    Decided,
    Exchange,
    Written,
    Finished,
    ClientWriting,
    ClientWritten,
    ExitChecked,
    PulseSent,
    Gated,
    HookBusy,
};

/// The test seams of one NexStar telescope driver, reached through nexstar_seams_for_testing(); empty in production.
/// A hook that takes a step runs at every step of its enum: a case returns at once for the steps it does not mean.
struct CelestronTelescopeSeams {
    /// At the start of a status poll tick, before its pause check and its first exchange, with no driver lock held.
    util::TestHook<void()> status_poll_before_tick;
    /// Once a status poll tick has planned its sample (whether it reads Slewing), before its site read and sample
    /// exchanges, with only status_poll_tick_mutex_ held.
    util::TestHook<void()> status_poll_after_plan;
    /// Between a status poll tick's sample and its publish, with only status_poll_tick_mutex_ held.
    util::TestHook<void()> status_poll_after_sample;
    /// In a status poll tick that asked the motor of an axis a GOTO or FindHome still drives beside a jog, between its
    /// answer and the use of it, with only status_poll_tick_mutex_ held; a newer command that lands here keeps the axis
    /// (#3371).
    util::TestHook<void()> leftover_axis_read;
    /// After a slew status read or the final blocking landing read, before the result is published, with no driver
    /// lock held.
    util::TestHook<void(SlewingReadStep)> slewing_read;
    /// In a PulseGuide's chunk chain, after the wait for the previous chunk and before the chunk takes mutex_ and the
    /// send gate, on the chain's thread with no driver lock held; a newer command that lands here must stop the chunk.
    util::TestHook<void()> pulse_chunk;
    /// When a motion command finds another one on the wire and is about to queue behind it in the send gate, with
    /// mutex_ held, so it may only note the fact. set() does not wait for a running call.
    util::TestHook<void()> send_queued;
    /// Around a failed motion's stop and a MoveAxis cap's outcome, with no driver lock held but, on the poll's thread,
    /// status_poll_tick_mutex_.
    util::TestHook<void(FailureStopStep)> failure_stop;
    /// Asked in a slew or Park body at each step, with mutex_ held, for the function to run there; the driver then runs
    /// that function with mutex_ released. mutex_ stays held when there is none (no hook, or an empty function), so
    /// production opens no gap. The hook itself must only choose the function.
    util::TestHook<SlewBodyHook(SlewBodyStep)> slew_body;
    /// Asked in the park's and the blocking slew's dispatch, after the flip decision and before the GOTO, with mutex_
    /// held, for the function to run there, as `slew_body`: it runs with mutex_ released (a blocking slew still holds
    /// initiator_mutex_).
    util::TestHook<std::function<void()>()> slew_dispatch;
    /// At each step of a host clock re-sync; ClockResyncStep says where each runs and which locks are held.
    util::TestHook<void(ClockResyncStep)> clock_resync;
    /// On the thread that tears a session down (a Disconnect, a relink or the destructor), once the slew slot is told
    /// to stop and before any slot is joined, so a case can release a body it holds in an exchange and the body cannot
    /// run on. mutex_ is free. What it throws is dropped.
    util::TestHook<void()> slew_cancelled;

    /// The slew slot, which runs the async slew and Park bodies.
    util::TestSpawn slew_spawn;
    /// The status poll slot, started at the end of a Connect (#2409).
    util::TestSpawn status_poll_spawn;
    /// The host clock re-sync slot (#2419).
    util::TestSpawn clock_resync_spawn;
    /// The verified-stop slot, started after the handset acknowledged a stop.
    util::TestSpawn stop_verify_spawn;
    /// Both pulse-guide slots, one per axis.
    util::TestSpawn pulse_spawn;
    /// Both MoveAxis cap slots, one per axis (#2651).
    util::TestSpawn move_axis_cap_spawn;
};

/// The seams of a driver from the NexStar factories, valid for its lifetime. Throws std::bad_cast on any other driver.
/// Not named like the CGX function, which takes the same type in this namespace.
CelestronTelescopeSeams& nexstar_seams_for_testing(TelescopeDriver& driver);

/// Test seams for the status poll (decision 0010). `driver` must come from the factories above; anything else is
/// ignored (poll_status_now_for_testing returns false).
/// Pauses (true) or resumes the poll body's own ticks; a direct tick below still runs. Returns once no body tick is in
/// flight, and a body tick that was already past the module's pause check measures nothing.
void set_status_poll_paused_for_testing(TelescopeDriver& driver, bool paused);
/// One poll tick on the calling thread (a full frame). False when the connection is gone or lost.
bool poll_status_now_for_testing(TelescopeDriver& driver);

/// Test seam: reads and clears the loss stamp (decision 0009 rule 3); nullopt when no loss was stamped. `driver` must
/// come from the NexStar factories (anything else throws std::bad_cast). Not named like the CGX seam, which takes the
/// same type in this namespace.
std::optional<util::TaskClock::clock::time_point> consume_nexstar_link_lost_at_for_testing(TelescopeDriver& driver);

/// Endpoint resolved at connect time by `connection_resolver` (#659); the
/// auto-detect factory below wraps it, tests inject a fake's endpoint.
std::unique_ptr<TelescopeDriver> create_celestron_telescope_deferred(
    int device_number, util::ConnectionResolver<ConnectionInfo> connection_resolver,
    std::optional<double> site_latitude_deg = std::nullopt, std::optional<double> site_longitude_deg = std::nullopt,
    std::optional<double> site_elevation_m = std::nullopt, std::optional<bool> sync_time_on_connect = std::nullopt,
    CelestronAlignmentSetting alignment = CelestronAlignmentSetting::Auto,
    util::TaskClock& clock = util::default_task_clock());

/// Replace the resolver's whole scan. Install and clear only while no connect is running.
void set_celestron_scan_for_testing(std::function<std::vector<CelestronPortInfo>()> scan);

/// The serial scan behind create_celestron_telescope_auto(); throws when nothing answers.
ConnectionInfo resolve_celestron_serial_auto(int mount_index);

// Auto-detect: scans serial ports, probes for a NexStar mount, creates the
// driver; mount_index selects which mount if several are found (0 = first).
// The scan runs at connect time, so construction succeeds while the mount is
// absent (#659).
std::unique_ptr<TelescopeDriver> create_celestron_telescope_auto(
    int device_number, int mount_index = 0, std::optional<double> site_latitude_deg = std::nullopt,
    std::optional<double> site_longitude_deg = std::nullopt, std::optional<double> site_elevation_m = std::nullopt,
    std::optional<bool> sync_time_on_connect = std::nullopt,
    CelestronAlignmentSetting alignment = CelestronAlignmentSetting::Auto,
    util::TaskClock& clock = util::default_task_clock());

} // namespace alpacacore::vendor::celestron
