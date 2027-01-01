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
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/zwo/zwo_mount_protocol_wrapper.h>

#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <string_view>
#include <thread>

namespace alpacacore::vendor::zwo {

/// Test-only view of the stored time: disconnected public getters must refuse even an offline anchor.
std::optional<std::chrono::system_clock::time_point> utc_anchor_for_testing(const TelescopeDriver& driver);

/// Test-only: replaces the GOTO slot's thread factory (call before the first slew), so a test can refuse a start.
void set_goto_spawn_for_testing(TelescopeDriver& driver, std::function<std::thread(std::function<void()>)> spawn);

/// Test-only: replaces the disconnect teardown slot's thread factory (call before the first Connected=false).
void set_teardown_spawn_for_testing(TelescopeDriver& driver, std::function<std::thread(std::function<void()>)> spawn);

/// Test-only: replaces the pulse drain slot's thread factory (call before the first PulseGuide), so a test can refuse
/// a start.
void set_pulse_spawn_for_testing(TelescopeDriver& driver, std::function<std::thread(std::function<void()>)> spawn);

/// Test-only: called with the frame prefix (":Sr", ":MS", ...) after a GOTO wire call is counted at the send gate and
/// before it is sent, with ":Mg" after a guide pulse step passed its check and before it is sent, and with ":Rv",
/// ":hC" and ":hP" right before a MoveAxis jog's, a FindHome's and a Park's command (after its slew window is armed),
/// and with ":Qe" or ":Qn" after a MoveAxis cap stop (#2651) on axis 0 or 1 is counted at its gate and before it is
/// sent. A hook that throws at ":Mg", ":Rv", ":hC" or ":hP" stands for that command failing to send (call before the
/// first slew or pulse). It must report that failure by throwing a std::exception, as the tests'
/// injected_send_failure() does: the pulse drain catches only std::exception around its ":Mg" call.
void set_goto_send_hook_for_testing(TelescopeDriver& driver, std::function<void(std::string_view)> hook);

/// Test-only: called with the initiator's name ("Park", "FindHome", "MoveAxis", "AbortSlew", "Unpark") after its GOTO
/// fence and before its first wire command (a MoveAxis also calls it with "MoveAxis fenced" right after its fence,
/// before it claims its axis), and with "<name> sent" ("Park sent", "FindHome sent", "MoveAxis sent" for
/// a jog, "Unpark sent") right after that command; with "MoveAxis stopped" after a MoveAxis(axis, 0) recorded its stop
/// and released its locks, before it puts Tracking back, and with "Sync stopped" where a Sync whose ":Q" ended a jog
/// does the same; with "Sync waits", under the driver's state mutex (so it may only signal), before that Sync waits for
/// a MoveAxis cap stop in flight; with "PulseGuideQueue" after a PulseGuide's checks and before
/// it queues its pulse, and with "PulseGuide" after it decided to start the pulse drain and before it starts it; and
/// with "Slew start" once a slew has the pair it goes to and before its checks (call before connecting).
void set_initiator_hook_for_testing(TelescopeDriver& driver, std::function<void(std::string_view)> hook);

/// Test-only (#2651): replaces the thread factory of both MoveAxis cap slots (one per axis), so a case can make a cap
/// body's start fail. Call only while no start is in flight. `driver` must come from the factories above; anything
/// else is ignored.
void set_move_axis_cap_spawn_for_testing(TelescopeDriver& driver,
                                         std::function<std::thread(std::function<void()>)> spawn);

/// Set the host clock re-sync thread factory before the first host clock event to exercise a refused start.
void set_clock_resync_spawn_for_testing(TelescopeDriver& driver,
                                        std::function<std::thread(std::function<void()>)> spawn);

/// Test-only: the host clock re-sync body (open-astro#2419) calls it with no driver state lock held: "started" on
/// entry, "decided" once it has read the client UTCDate write generation, "exchange" each time it holds the motion
/// initiators off (initiator_mutex_) and is about to enter its ":SMTI" exchange, "waiting" each time it finds motion
/// (or a motion command starting) and waits, "sent" after its ":SMTI" was acknowledged and before it publishes, and
/// "done" on every way out, after the publish. on_host_clock_changed() calls it with "deferred" between a failed
/// try_lock of the transition lock and setting the pending flag, and set_connected() with "released" once it has
/// released that lock, before it looks for the flag (call before connecting).
void set_clock_resync_hook_for_testing(TelescopeDriver& driver, std::function<void(std::string_view)> hook);

/// Test-only: after the periodic mount time read releases the wire and before publishing its UTC anchor.
/// Install before connecting.
void set_time_sampled_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);

/// Test-only (#2966): the stop check calls it with no driver lock held, with "before_start" in its start gap (the
/// request is taken, the body not yet started) and with "read_status" before each status read of its body. A
/// Disconnect calls it with "disconnecting" once Connected reads false and before it resets any other state, with
/// transition_mutex_ held (call before connecting).
void set_stop_verify_hook_for_testing(TelescopeDriver& driver, std::function<void(std::string_view)> hook);

std::unique_ptr<TelescopeDriver> create_zwo_telescope(int device_number, const ConnectionInfo& connection_info,
                                                      util::TaskClock& clock = util::default_task_clock());

std::unique_ptr<TelescopeDriver> create_zwo_telescope_with_site(
    int device_number, const ConnectionInfo& connection_info, std::optional<double> site_latitude_deg,
    std::optional<double> site_longitude_deg, std::optional<double> site_elevation_m,
    std::optional<bool> sync_time_on_connect, util::TaskClock& clock = util::default_task_clock());

} // namespace alpacacore::vendor::zwo
