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
#include <alpacacore/util/test_seams.h>
#include <alpacacore/vendor/zwo/zwo_mount_protocol_wrapper.h>

#include <chrono>
#include <memory>
#include <optional>
#include <string_view>

namespace alpacacore::vendor::zwo {

/// Test-only view of the stored time: disconnected public getters must refuse even an offline anchor.
std::optional<std::chrono::system_clock::time_point> utc_anchor_for_testing(const TelescopeDriver& driver);

/// Test seams of the ZWO AM telescope (issue #3888): each field is one hook point or one slot's thread factory. Empty
/// in production.
struct ZwoTelescopeSeams {
    /// Called with a command's name before it is sent; it may block. A GOTO wire call (":Sr", ":Sd", ":MS", ":SMGE",
    /// ...) and a MoveAxis cap stop (":Qe" or ":Qn", axis 0 or 1, #2651) call it once counted at their send gate, and
    /// a guide pulse step (":Mg") once counted after its check, each on its own body with mutex_ released; ":Sr", ":Sd"
    /// and ":MS" run under target_write_mutex_. ":Rv" (a MoveAxis jog), ":hC" (FindHome) and ":hP" (Park) run on the
    /// caller's thread once the slew window is armed, with initiator_mutex_ held. ":MS accepted" comes after the mount
    /// accepted a GOTO and before the driver watches it, with the locks of ":MS".
    /// A hook that throws at ":Mg", ":Rv", ":hC" or ":hP" stands for that command failing to send. It must throw a
    /// std::exception, as the tests' injected_send_failure() does: the pulse drain catches only that around ":Mg".
    util::TestHook<void(std::string_view)> goto_send;
    /// Called on the initiator's thread, never with mutex_ held; it may block. "Park", "FindHome", "MoveAxis" and
    /// "AbortSlew" come after the initiator's GOTO fence and before its first wire command, "MoveAxis fenced" right
    /// after that fence and before the axis claim, and "Park sent", "FindHome sent" and "MoveAxis sent" (a jog) right
    /// after the command, all with initiator_mutex_ held. "MoveAxis stopped" is that point of a MoveAxis(axis, 0).
    /// "MoveAxis restoring" comes once that stop is recorded and before it puts Tracking back, with no driver lock
    /// held, and "Sync restoring" where a Sync whose ":Q" ended a jog does the same. "Sync waits" comes before that
    /// Sync waits for a MoveAxis cap stop in flight, with initiator_mutex_ held. "Sync stopped" and "Sync sent" come
    /// right after the ":Q" of a Sync and after its sync command was accepted, with target_write_mutex_ held. "Unpark"
    /// and "Unpark sent" are the same points, with initiator_mutex_ held too. "Slew start" comes once a slew has its
    /// target and before its checks, with no driver lock held.
    /// "SlewToTargetAsync" comes after the slew claimed the axes and before it waits for initiator_mutex_, and
    /// "PulseGuideQueue" after a PulseGuide's checks and before it queues its pulse, both with no driver lock held.
    /// "fence waits" comes from any command, connect, disconnect or destructor whose GOTO fence took the claim and is
    /// to wait for a GOTO wire call in flight, with that caller's locks held. "PulseGuide" comes between the decision
    /// to start the pulse drain and its start, with pulse_start_mutex_ held.
    util::TestHook<void(std::string_view)> initiator;
    /// The host clock re-sync (#2419). Its body calls it with "started" on entry, "decided" once it has read the client
    /// UTCDate write generation, "waiting" each time it finds motion (or a motion command starting) and waits, "sent"
    /// after its ":SMTI" was acknowledged and before it publishes, and "done" on every way out, after the publish, all
    /// with no driver lock held; "exchange" comes each time it is about to enter its ":SMTI" exchange, with
    /// initiator_mutex_ held. on_host_clock_changed() calls it with "deferred" between a failed try_lock of
    /// transition_mutex_ and setting the pending flag, and set_connected() with "released" once it has released that
    /// lock and before it looks for the flag, both with no driver lock held. "done" and "released" run in a destructor,
    /// so what the hook throws there is dropped.
    util::TestHook<void(std::string_view)> clock_resync;
    /// On the poll body, after the periodic mount time read released the wire and before its UTC anchor is published,
    /// with no driver lock held.
    util::TestHook<void()> time_sampled;
    /// The stop check (#2966) calls it with "before_start" once its request is taken and before its body starts, with
    /// stop_verify_start_mutex_ held (and transition_mutex_ when a Connect starts it), and with "read_status" before
    /// each status read of its body, or "verified" when the stop is verified and that is not noted yet, with no driver
    /// lock held. A Disconnect calls it with "disconnecting" once
    /// Connected reads false and before it resets any other state, with transition_mutex_ held. The thread that stops
    /// the telemetry poll calls it with "poll_stop" between its request and its join (#3371): a Connect or the
    /// destructor with transition_mutex_ held, the disconnect teardown body with no driver lock of its own. "poll_stop"
    /// also runs in the destructor, so what the hook throws there is dropped.
    util::TestHook<void(std::string_view)> stop_verify;

    /// The GOTO slot. Set it before the first slew.
    util::TestSpawn goto_spawn;
    /// The disconnect teardown slot. Set it before the first Connected=false.
    util::TestSpawn teardown_spawn;
    /// Both pulse drain slots, one per axis. Set it before the first PulseGuide.
    util::TestSpawn pulse_spawn;
    /// Both MoveAxis cap slots, one per axis (#2651). Set it while no start is in flight.
    util::TestSpawn move_axis_cap_spawn;
    /// The host clock re-sync slot. Set it before the first host clock event.
    util::TestSpawn clock_resync_spawn;
    /// The stop check slot (#2966). Set it while no start is in flight.
    util::TestSpawn stop_verify_spawn;
};

/// The seams of a driver from the factories below, valid for its lifetime. Throws std::bad_cast on any other driver.
ZwoTelescopeSeams& seams_for_testing(TelescopeDriver& driver);

std::unique_ptr<TelescopeDriver> create_zwo_telescope(int device_number, const ConnectionInfo& connection_info,
                                                      util::TaskClock& clock = util::default_task_clock());

std::unique_ptr<TelescopeDriver> create_zwo_telescope_with_site(
    int device_number, const ConnectionInfo& connection_info, std::optional<double> site_latitude_deg,
    std::optional<double> site_longitude_deg, std::optional<double> site_elevation_m,
    std::optional<bool> sync_time_on_connect, util::TaskClock& clock = util::default_task_clock());

} // namespace alpacacore::vendor::zwo
