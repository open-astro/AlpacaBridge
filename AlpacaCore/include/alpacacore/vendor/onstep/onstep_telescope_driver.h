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
#include <alpacacore/util/test_seams.h>
#include <alpacacore/vendor/onstep/onstep_protocol_wrapper.h>

#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <string>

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

/// Test seams of the OnStep telescope (issue #3887): each field is one hook point or one slot's thread factory.
/// Empty in production.
struct OnStepTelescopeSeams {
    /// In a Park or FindHome, between releasing the driver locks and starting its background part (#1430), so a case
    /// can land a newer command in that gap. No driver lock held.
    util::TestHook<void()> park_home_before_start;
    /// On the thread of a clean set_connected(false), with the state lock released and the close not yet sent, so a
    /// case can read a getter while the close is in flight (decision 0016, #1449).
    util::TestHook<void()> disconnect_before_close;
    /// In a status poll tick, between its sample and its publish, with no driver lock held, so a case can land a client
    /// write there.
    util::TestHook<void()> status_poll_after_sample;
    /// In PulseGuide, after it releases the driver locks and before the pulse-end body starts, with no driver lock
    /// held: the gap in which an earlier pulse's body can take the operation lock.
    util::TestHook<void()> pulse_guide_gap;
    /// In a MoveAxis re-send tick, after its status and altitude reads and before the re-send, with the driver locks
    /// held. When it returns true the tick ends the move there, as a cancel that landed between those reads and the
    /// re-send would (decision 0006 rule 3, #1728). It must not call the driver.
    util::TestHook<bool()> move_axis_resend_before_send;
    /// In MoveAxis, under the state and operation locks, right before a move's rate command goes out (#2651), so a
    /// case can pass the cap's deadline while a renewal is on the wire.
    util::TestHook<void()> move_axis_send;
    /// On the thread of a non-zero MoveAxis, with the driver locks released and its re-send body not yet started
    /// (#3371), so a case can land a Disconnect in that window.
    util::TestHook<void()> move_axis_resend_before_start;
    /// On the thread of a non-zero MoveAxis, after the re-send start, with the driver locks released and the axis's cap
    /// body not yet started (#2651), so a case can land a second MoveAxis on the axis. Release anything the hook
    /// blocks on before clearing it.
    util::TestHook<void()> move_axis_cap_before_start;
    /// In a MoveAxis cap body, once its verified stop has ended with an outcome to keep (the cap's text or a stop that
    /// did not verify) and before it takes the state lock to keep it, with no driver lock held (#2885): a case lands a
    /// newer command there.
    util::TestHook<void()> move_axis_cap_before_outcome;
    /// In the AbortSlew stop check, with neither the operation lock nor the state lock held (#2698). The argument names
    /// the point: "before_start" (the request is taken, the body not yet started; the start mutex is held, so a case
    /// calls AbortSlew there from another thread, #4057), "body_start" (first on the body's own thread, #2960: a case
    /// can wait for that thread to park on the clock), "read_status" (before each status read of the body) or
    /// "verified" (the stop is verified and that is not noted yet).
    util::TestHook<void(const char*)> abort_verify;
    /// At the start of each host clock re-sync body, with no driver lock held (#2419), so a case can land a client
    /// command between the host clock change and the re-sync's write.
    util::TestHook<void()> clock_resync_before_lock;
    /// In set_connected(), before it waits for the operation lock, with only the transition lock held, so a case can
    /// land a link loss there.
    util::TestHook<void()> connect_before_state_lock;
    /// As the poll's loss is about to be declared to the held link, on the poll thread with no driver lock held (or in
    /// the relink): a case holds the poll there while a Connect runs (#3921).
    util::TestHook<void()> poll_loss_before_declare;
    /// As set_connected() returns, just before it releases the transition lock, which it still holds (#2419): a case
    /// lands a host clock change there, from another thread. Runs in a destructor, so what it throws is dropped.
    util::TestHook<void()> connected_before_transition_unlock;

    /// The MoveAxis re-send slot (#1458).
    util::TestSpawn move_axis_resend_spawn;
    /// Both MoveAxis cap slots, one per axis (#2651).
    util::TestSpawn move_axis_cap_spawn;
    /// The Park/FindHome slot (#1430).
    util::TestSpawn park_home_spawn;
    /// The status poll slot, started at the end of a connect (#1895).
    util::TestSpawn status_poll_spawn;
    /// The connect and disconnect task (#2885). Set it before the first connect or disconnect.
    util::TestSpawn connection_spawn;
    /// The pulse-end measurement slot (#2885).
    util::TestSpawn pulse_measurement_spawn;
    /// The host clock re-sync slot (#2885).
    util::TestSpawn clock_resync_spawn;
};

/// The seams of a driver from the factories above, valid for its lifetime. Throws std::bad_cast on any other driver.
OnStepTelescopeSeams& seams_for_testing(TelescopeDriver& driver);

/// Test controls of the status poll (decision 0010, #1783). `driver` must come from the factories above; anything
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
/// False once the current pulse-end body has returned, or when none was started.
bool pulse_measurement_running_for_testing(const TelescopeDriver& driver);
/// The same, and false once that body was told to stop, even while it is still sampling (#3371).
bool pulse_measurement_live_for_testing(const TelescopeDriver& driver);
/// True while the current host clock re-sync body has not returned (#2419).
bool clock_resync_running_for_testing(const TelescopeDriver& driver);
/// One :GU# exchange from the calling thread without the operation lock, which the driver's exchange gate refuses
/// (#2885). Returns the refusal's message, empty when the exchange went out. `driver` must come from the factories
/// above.
std::string exchange_without_operation_lock_for_testing(TelescopeDriver& driver);

}  // namespace alpacacore::vendor::onstep
