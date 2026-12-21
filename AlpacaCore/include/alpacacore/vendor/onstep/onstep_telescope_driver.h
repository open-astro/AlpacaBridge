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
#include <alpacacore/util/connection_resolver.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/onstep/onstep_protocol_wrapper.h>

#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <thread>

namespace alpacacore::vendor::onstep {

// `clock` drives every wait, sleep and deadline of the driver (decision 0005),
// and the wrapper's link-loss stamps while it is connected. Tests inject a
// FakeTaskClock.
std::unique_ptr<TelescopeDriver> create_onstep_telescope(int device_number, const ConnectionInfo& connection_info,
                                                         util::TaskClock& clock = util::default_task_clock());

std::unique_ptr<TelescopeDriver> create_onstep_telescope_with_site(
    int device_number, const ConnectionInfo& connection_info, std::optional<double> site_latitude_deg,
    std::optional<double> site_longitude_deg, std::optional<double> site_elevation_m,
    std::optional<bool> sync_time_on_connect, util::TaskClock& clock = util::default_task_clock());

/// Endpoint resolved at connect time by `connection_resolver` (#659); the
/// auto-detect factory below wraps it, tests inject a fake's endpoint.
std::unique_ptr<TelescopeDriver> create_onstep_telescope_deferred(
    int device_number, util::ConnectionResolver<ConnectionInfo> connection_resolver,
    std::optional<double> site_latitude_deg = std::nullopt, std::optional<double> site_longitude_deg = std::nullopt,
    std::optional<double> site_elevation_m = std::nullopt, std::optional<bool> sync_time_on_connect = std::nullopt);

/// Replace the resolver's whole scan. Install and clear only while no connect is running.
void set_onstep_scan_for_testing(std::function<std::vector<OnStepPortInfo>()> scan);

/// The serial scan behind create_onstep_telescope_auto(); throws when nothing answers.
ConnectionInfo resolve_onstep_serial_auto(int mount_index);

// Auto-detect: the scan runs at connect time, so construction succeeds while
// the mount is absent (#659).
std::unique_ptr<TelescopeDriver> create_onstep_telescope_auto(int device_number, int mount_index = 0,
                                                              std::optional<double> site_latitude_deg = std::nullopt,
                                                              std::optional<double> site_longitude_deg = std::nullopt,
                                                              std::optional<double> site_elevation_m = std::nullopt,
                                                              std::optional<bool> sync_time_on_connect = std::nullopt);

/// Test seam: runs `hook` in a Park or FindHome between releasing the driver
/// lock and starting its background part (#1430), so a case can land a newer
/// command in that gap. Set only while no Park or FindHome is in flight.
/// `driver` must come from the factories above; anything else is ignored.
void set_park_home_before_start_for_testing(TelescopeDriver& driver, std::function<void()> hook);

/// Test seam: replaces the thread factory of the driver's MoveAxis re-send
/// slot, so a case can make a body's start fail (#1458). Call only while no
/// start is in flight. `driver` must come from the factories above; anything
/// else is ignored.
void set_move_axis_resend_spawn_for_testing(TelescopeDriver& driver,
                                            std::function<std::thread(std::function<void()>)> spawn);

/// Test seam (issue #2651): replaces the thread factory of both MoveAxis cap slots (one per axis), so a case can make
/// a cap body's start fail or find its thread. Call only while no start is in flight. `driver` must come from the
/// factories above; anything else is ignored.
void set_move_axis_cap_spawn_for_testing(TelescopeDriver& driver,
                                         std::function<std::thread(std::function<void()>)> spawn);

/// Test seam: replaces the thread factory of the driver's Park/FindHome
/// slot, so a case can hold a body's thread before it runs (#1430). Call only
/// while no start is in flight. `driver` must come from the factories above;
/// anything else is ignored.
void set_park_home_spawn_for_testing(TelescopeDriver& driver, std::function<std::thread(std::function<void()>)> spawn);

/// Test seam: replaces the thread factory of the driver's status poll slot, so
/// a case can make the poll's start at the end of a connect fail (#1895). Call
/// only while no connect is in flight. `driver` must come from the factories
/// above; anything else is ignored.
void set_status_poll_spawn_for_testing(TelescopeDriver& driver,
                                       std::function<std::thread(std::function<void()>)> spawn);

/// Test seam (#2885): replaces the thread factory of the driver's connect and disconnect task, so a case can hold
/// a Connect after it is in flight and before it takes the transition lock. Set it before the first connect or
/// disconnect. `driver` must come from the factories above; anything else is ignored.
void set_connection_spawn_for_testing(TelescopeDriver& driver, std::function<std::thread(std::function<void()>)> spawn);

/// Test seams (#2885): replace the thread factory of the pulse-end measurement slot and of the host clock re-sync
/// slot, so a case can make their start fail. Call with no PulseGuide or re-sync in flight.
void set_pulse_measurement_spawn_for_testing(TelescopeDriver& driver,
                                             std::function<std::thread(std::function<void()>)> spawn);
void set_clock_resync_spawn_for_testing(TelescopeDriver& driver,
                                        std::function<std::thread(std::function<void()>)> spawn);

/// Test seam: `hook` runs on the thread of a clean set_connected(false), with
/// the driver's state lock released and the close not yet sent, so a case can
/// read a getter while the close is in flight (decision 0016, #1449). Pass an
/// empty function to clear it. `driver` must come from the factories above;
/// anything else is ignored.
void set_disconnect_before_close_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);

/// Test seams of the status poll (decision 0010, #1783). `driver` must come from the factories above; anything
/// else is ignored (poll_status_now_for_testing returns false).
/// Stops the poll body and joins it (true), so it parks no waiter on a fake task clock and a connect does not
/// start it, or starts it again (false). Call with no driver call in flight on the calling thread.
void set_status_poll_paused_for_testing(TelescopeDriver& driver, bool paused);
/// One poll tick on the calling thread, paused or not; `full` reads Alt/Az and retries an unread site too.
/// False when the connection is gone or lost.
bool poll_status_now_for_testing(TelescopeDriver& driver, bool full = true);
/// One poll tick as the regular poll's tick number `tick` (0 is the first). Every tenth tick after the first also
/// reads the pier-side settings (#2179).
bool poll_status_tick_for_testing(TelescopeDriver& driver, int tick);
/// False once the poll body is cancelled (a disconnect has taken it), even while it is still sampling.
bool status_poll_running_for_testing(const TelescopeDriver& driver);
/// True once the status poll's own loss latch is set (PolledState::link_lost()): a loss the poll reported, not one
/// only the protocol wrapper recorded, which Connected reads the same.
bool status_poll_link_lost_for_testing(const TelescopeDriver& driver);
/// Runs between a tick's sample and its publish, with no driver lock held, so a case can land a client write
/// there. Pass an empty function to clear it.
void set_status_poll_after_sample_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);
/// False once the current pulse-end body has returned, or when none was started.
bool pulse_measurement_running_for_testing(const TelescopeDriver& driver);
/// The same, and false once that body was told to stop, even while it is still sampling (#3371).
bool pulse_measurement_live_for_testing(const TelescopeDriver& driver);
/// Runs in PulseGuide after it releases the driver locks and before the pulse-end body starts, with no driver
/// lock held: the gap in which an earlier pulse's body can take the operation lock. Pass an empty function to
/// clear it.
void set_pulse_guide_gap_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);

/// Test seam: `hook` runs in a MoveAxis re-send tick after its status and
/// altitude reads and before the re-send, with the driver locks held; when it
/// returns true the tick ends the move there, as a cancel that landed between
/// those reads and the re-send would (decision 0006 rule 3, #1728). The hook
/// must not call the driver. Pass an empty function to clear it.
void set_move_axis_resend_before_send_hook_for_testing(TelescopeDriver& driver, std::function<bool()> hook);

/// Test seam (issue #2651): runs in MoveAxis under the driver's state and operation locks, right before a move's
/// rate command goes out, so a case can pass the cap's deadline while a renewal is on the wire. `driver` must come
/// from the factories above; anything else is ignored.
void set_move_axis_send_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);

/// Test seam (#3371): runs on the thread of a non-zero MoveAxis, with the driver locks released and its re-send body
/// not yet started, so a case can land a Disconnect in that window. Pass an empty function to clear it. `driver` must
/// come from the factories above; anything else is ignored.
void set_move_axis_resend_before_start_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);

/// Test seam (issue #2651): runs on the thread of a non-zero MoveAxis, after the re-send start, with the driver locks
/// released and the axis's cap body not yet started, so a case can land a second MoveAxis on the axis in that window.
/// Pass an empty function to clear it, and release anything the hook blocks on first. `driver` must come from the
/// factories above; anything else is ignored.
void set_move_axis_cap_before_start_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);
/// Test seam (#2885): `hook` runs in a MoveAxis cap body once its verified stop has ended with an outcome to keep (the
/// cap's text or a stop that did not verify), before the body takes the state lock to keep it, with no driver lock
/// held: a case lands a newer command there. Pass an empty function to clear it.
void set_move_axis_cap_before_outcome_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);

/// Test seam (issue #2698): runs with no driver lock held, in the AbortSlew stop check's start gap (`where` is
/// "before_start": the request is taken, the body not yet started), first on the body's own thread ("body_start",
/// issue #2960: a case can wait for that thread to park on the clock) and before each status read of its body
/// ("read_status"). Pass an empty function to clear it. `driver` must come from the factories above.
void set_abort_verify_hook_for_testing(TelescopeDriver& driver, std::function<void(const char*)> hook);

/// Test seams of the host clock re-sync (open-astro#2419). `hook` runs at the start of each re-sync body, with no
/// driver lock held, so a case can land a client command between the host clock change and the re-sync's write.
/// Pass an empty function to clear it. `driver` must come from the factories above; anything else is ignored.
void set_clock_resync_before_lock_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);
/// True while the current re-sync body has not returned.
bool clock_resync_running_for_testing(const TelescopeDriver& driver);
/// Test seam: `hook` runs in set_connected() between its pre-lock link check and the operation lock, with only the
/// transition lock held, so a case can land a link loss the pre-lock check missed. Pass an empty function to clear it.
void set_connect_before_state_lock_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);
/// Test seam: `hook` runs as set_connected() returns, after the rest of the call and just before it releases the
/// transition lock, which it still holds (#2419): a case lands a host clock change there, from another thread. Pass an
/// empty function to clear it.
void set_connected_before_transition_unlock_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);
/// Test seam (#2885): one :GU# exchange from the calling thread without the operation lock, which the driver's
/// exchange gate refuses. Returns the refusal's message, empty when the exchange went out. `driver` must come from the
/// factories above.
std::string exchange_without_operation_lock_for_testing(TelescopeDriver& driver);

}  // namespace alpacacore::vendor::onstep
