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
#include <alpacacore/vendor/celestron/celestron_protocol_wrapper.h>

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <thread>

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

/// Test seam: replaces the thread factory of the driver's slew slot, so a case
/// can make a body's start fail. Call only while no start is in flight.
/// `driver` must come from the factories above; anything else is ignored.
void set_slew_spawn_for_testing(TelescopeDriver& driver, std::function<std::thread(std::function<void()>)> spawn);

/// Same for the status poll slot, so a case can make the poll's start at the end of a Connect fail (#2409).
void set_status_poll_spawn_for_testing(TelescopeDriver& driver,
                                       std::function<std::thread(std::function<void()>)> spawn);

/// Same for the host-clock re-sync worker, so refusal can be observed before the next clock event.
void set_clock_resync_spawn_for_testing(TelescopeDriver& driver,
                                        std::function<std::thread(std::function<void()>)> spawn);

/// Same for the verified-stop worker, so a case can refuse its start after the handset acknowledged a stop.
void set_stop_verify_spawn_for_testing(TelescopeDriver& driver,
                                       std::function<std::thread(std::function<void()>)> spawn);

/// Same for both pulse-guide slots (one per axis), so a case can make a chain start fail.
void set_pulse_spawn_for_testing(TelescopeDriver& driver, std::function<std::thread(std::function<void()>)> spawn);

/// Same for both MoveAxis cap slots (one per axis, issue #2651), so a case can make a cap body's start fail.
void set_move_axis_cap_spawn_for_testing(TelescopeDriver& driver,
                                         std::function<std::thread(std::function<void()>)> spawn);

/// Test seams for the status poll (decision 0010). `driver` must come from the factories above; anything else is
/// ignored (poll_status_now_for_testing returns false).
/// Pauses (true) or resumes the poll body's own ticks; a direct tick below still runs. Returns once no body tick is in
/// flight, and a body tick that was already past the module's pause check measures nothing.
void set_status_poll_paused_for_testing(TelescopeDriver& driver, bool paused);
/// One poll tick on the calling thread (a full frame). False when the connection is gone or lost.
bool poll_status_now_for_testing(TelescopeDriver& driver);
/// Runs between the poll's sample and its publish, without any driver lock held; null clears it.
void set_status_poll_after_sample_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);
/// Runs at the start of a poll tick, before its pause check and its first exchange, without any driver lock held; null
/// clears it.
void set_status_poll_before_tick_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);
/// Runs once a poll tick has planned its sample (whether it reads Slewing), before its site read and sample exchanges,
/// without any driver lock held; null clears it.
void set_status_poll_after_plan_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);
enum class SlewingReadStep : std::uint8_t { Status, BlockingLanding };
/// Runs after a slew status or final blocking landing read, before publication and with no driver lock held.
void set_slewing_read_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook,
                                       SlewingReadStep step = SlewingReadStep::Status);
/// Runs in a PulseGuide's chunk chain after the wait for the previous chunk and before the chunk takes mutex_ and the
/// send gate, on the chain's thread with no driver lock held; a newer command that lands here must stop the chunk.
/// Null clears it.
void set_pulse_chunk_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);
/// Runs when a motion command finds another one on the wire and is about to queue behind it in the send gate, with the
/// driver's state mutex held, so it may only note the fact. Null clears it.
void set_send_queued_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);
enum class FailureStopStep : std::uint8_t { BeforeSend, BeforePublish, AxisCapPublish };
/// Runs without a driver lock before the failed motion's stop attempt or before publishing its result.
void set_failure_stop_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook,
                                       FailureStopStep step = FailureStopStep::BeforeSend);
/// What a slew-slot body passes its test hook: reads the body's own stop reason (None, Cancelled or Superseded).
using SlewBodyStopReason = std::function<util::StopReason()>;
using SlewBodyHook = std::function<void(const SlewBodyStopReason&)>;
enum class SlewBodyStep : std::uint8_t { Dispatched, BeforeLanding, Landed, TrackingRestored, Measured };
/// Runs without the driver mutex after dispatch, or at the selected boundary in async GOTO completion.
void set_slew_body_hook_for_testing(TelescopeDriver& driver, SlewBodyHook hook,
                                    SlewBodyStep step = SlewBodyStep::Dispatched);
/// Runs in the park's and the blocking slew's dispatch, after the flip decision and before the GOTO, with mutex_
/// released (a blocking slew still holds its initiator lock); null clears it.
void set_slew_dispatch_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);

/// The steps of a host clock re-sync (open-astro#2419) a test hook sees. In the body, each with no driver lock held:
/// Decided once it has read the client write generation and before its first time write, Exchange right before each
/// try at the time write's own exchange (its motion check), Written after the write and before its publish, Finished
/// as the body returns, whatever it did. Around it: ClientWriting and ClientWritten just before and after a client
/// UTCDate write's exchange (under transition_mutex_ and the initiator lock; ClientWriting also before a client
/// SiteLatitude or SiteLongitude write), ExitChecked at each pass of set_connected()'s exit with
/// the re-sync gate held, PulseSent once a PulseGuide's first write is out and before its send gate closes (under
/// the initiator lock only), Gated as set_connected() takes the re-sync gate (with it and transition_mutex_ held),
/// HookBusy when on_host_clock_changed() found the gate held (on the timer thread, no driver lock held).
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
/// Runs at each step of a re-sync body; null clears it.
void set_clock_resync_hook_for_testing(TelescopeDriver& driver, std::function<void(ClockResyncStep)> hook);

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
