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
#include <alpacacore/util/pointing.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/test_seams.h>
#include <alpacacore/vendor/bisque/bisque_protocol_wrapper.h>

#include <functional>
#include <memory>
#include <optional>

namespace alpacacore::vendor::bisque {

namespace detail {
// open-astro#627: the argument checks the coordinate slew/sync forms and
// MoveAxis run before the connection check and any TheSkyX call. Free
// functions so a test can call them without constructing a driver.
// Throws InvalidValue for a non-finite or out-of-range RA (checked first) or Dec.
inline void validate_ra_dec(double ra, double dec, const char* operation = "SlewToCoordinates") {
    util::validate_ra_dec(ra, dec, operation);
}
// Throws InvalidValue for a non-finite MoveAxis rate.
void validate_move_axis_rate(double rate);
}  // namespace detail

std::unique_ptr<TelescopeDriver> create_bisque_telescope(int device_number, const ConnectionInfo& connection_info,
                                                         util::TaskClock& clock = util::default_task_clock());

std::unique_ptr<TelescopeDriver> create_bisque_telescope_with_site(int device_number,
                                                                   const ConnectionInfo& connection_info,
                                                                   std::optional<double> site_latitude_deg,
                                                                   std::optional<double> site_longitude_deg,
                                                                   std::optional<double> site_elevation_m,
                                                                   util::TaskClock& clock = util::default_task_clock());

/// Test seams of the Bisque telescope (issue #3888): each field is one hook point or one slot's thread factory. Empty
/// in production.
struct BisqueTelescopeSeams {
    /// On the SlewToCoordinates thread, once IsSlewComplete has answered true and the landing gate has its outcome,
    /// before the wait applies Slewing false, with no driver lock held.
    util::TestHook<void()> slew_complete;
    /// In AbortSlew, once it has cleared the motion state and before its first stop goes out, with only the initiator
    /// lock held.
    util::TestHook<void()> stopping;
    /// Once a driver stop has been sent, before the driver takes its state lock again: in AbortSlew after its first
    /// stop, sent or failed, with only the initiator lock held (so it must not start or abort a motion), and on the
    /// body of a Park, FindHome or slew deadline once its stop has verified or failed, with no driver lock held.
    util::TestHook<void()> stop_sent;
    /// On the caller of a slew or a Park, once TheSkyX has answered the command (accepted or refused) and before the
    /// driver applies that answer, with only the initiator lock held (#4012).
    util::TestHook<void()> motion_answered;
    /// On the FindHome body, once its FindHome is answered and before it checks that it still owns the home and first
    /// asks IsSlewComplete, with no driver lock held.
    util::TestHook<void()> home_answered;
    /// On the thread of a non-zero MoveAxis, with the driver locks released and the axis's cap body not yet started
    /// (#2651), so a case can land a second MoveAxis on the axis. Release anything the hook blocks on before clearing
    /// it.
    util::TestHook<void()> move_axis_cap_before_start;
    /// In the stop check (#2966). The argument names the point: "before_start" (the request is taken, the body not yet
    /// started; what it throws counts as a refused start) or "read_status" (before each status read of the body). No
    /// driver lock is held, except that "before_start" of a reconnect's check runs with the transition lock held.
    util::TestHook<void(const char*)> abort_verify;
    /// On the Park, FindHome or PulseGuide caller, after the command's state write and before its body starts on the
    /// operation slot, with no driver lock held.
    util::TestHook<void()> motion_start;
    /// Where a motion command, SetPark or Unpark is about to wait for its turn behind another motion command (#4049),
    /// with no driver lock held.
    util::TestHook<void()> before_initiator_lock;

    /// Both MoveAxis cap slots, one per axis (#2651). Set it while no start is in flight.
    util::TestSpawn move_axis_cap_spawn;
    /// The status poll slot, started at the end of a connect (#2880). Set it while no start is in flight.
    util::TestSpawn status_poll_spawn;
    /// The Park and FindHome slot (#2880). Set it while no start is in flight.
    util::TestSpawn motion_spawn;
    /// The PulseGuide slot (#2880). Set it while no start is in flight.
    util::TestSpawn pulse_guide_spawn;
    /// The slew stop slot (#2699), not the stop check's. Set it while no start is in flight.
    util::TestSpawn slew_stop_spawn;
};

/// The seams of a driver from the factories above, valid for its lifetime. Throws std::bad_cast on any other driver.
BisqueTelescopeSeams& seams_for_testing(TelescopeDriver& driver);

/// Test seam: reads and clears the loss stamp (decision 0009 rule 3); nullopt when no loss was stamped. `driver` must
/// come from the Bisque factories (anything else throws std::bad_cast).
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(TelescopeDriver& driver);

/// Test seams of the status poll (decision 0010): stop or resume its ticks, and run one tick on the calling thread
/// (paused or not; false when the connection is gone). A pause holds across a reconnect. `driver` must come from the
/// factories above; anything else is ignored.
void set_status_poll_paused_for_testing(TelescopeDriver& driver, bool paused);
bool poll_status_now_for_testing(TelescopeDriver& driver);
/// Run a probe with the poll paused. The hook runs after sampling and before publication, with no locks held.
void probe_before_publish_for_testing(TelescopeDriver& driver, const std::function<void()>& hook);

/// Whether the 8 s Slewing hold (decision 0022) is open now, on the driver's task clock. A Slewing read cannot tell
/// once the slew's own flag is down, so the clear sites that lower it too (a disconnect, a landing) are pinned here.
bool slew_hold_active_for_testing(TelescopeDriver& driver);
/// Whether the 8 s hold was cleared rather than left to expire. A lost link is declared only once its fault has
/// stood past util::kLinkStalenessBound (30 s), so the window has always expired by then and active() cannot show
/// the lost-link Disconnect's clear; this reads the deadline itself.
bool slew_hold_cleared_for_testing(TelescopeDriver& driver);

} // namespace alpacacore::vendor::bisque
