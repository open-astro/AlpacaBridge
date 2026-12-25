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
#include <alpacacore/vendor/bisque/bisque_protocol_wrapper.h>

#include <functional>
#include <memory>
#include <optional>
#include <thread>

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

/// Test seam: reads and clears the loss stamp (decision 0009 rule 3); nullopt when no loss was stamped. `driver` must
/// come from the Bisque factories (anything else throws std::bad_cast).
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(TelescopeDriver& driver);

/// Test seams of the status poll (decision 0010): stop or resume its ticks, and run one tick on the calling thread
/// (paused or not; false when the connection is gone). A pause holds across a reconnect. `driver` must come from the
/// factories above; anything else is ignored.
void set_status_poll_paused_for_testing(TelescopeDriver& driver, bool paused);
bool poll_status_now_for_testing(TelescopeDriver& driver);
/// Runs `hook` on the SlewToCoordinates thread once IsSlewComplete has answered true and the position is published,
/// before the wait applies Slewing false; no driver lock is held. An empty hook removes it.
void set_slew_complete_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);
/// Runs `hook` once a driver stop has been sent (the synchronous deadline, an unconfirmed slew, a motion bound, or
/// AbortSlew's first stop), before the driver takes its state lock again; only the initiator lock is held. An empty
/// hook removes it.
void set_stop_sent_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);
/// Test seam (issue #2651): replaces the thread factory of both MoveAxis cap slots (one per axis), so a case can make
/// a cap body's start fail. Call only while no start is in flight. A driver not from the factories is ignored.
void set_move_axis_cap_spawn_for_testing(TelescopeDriver& driver,
                                         std::function<std::thread(std::function<void()>)> spawn);
/// Test seams (#2880): replace the thread factory of the status poll slot (its start at the end of a Connect), of the
/// Park and FindHome slot, and of the PulseGuide slot, so a case can make that start fail. Call only while the slot
/// has no start in flight. A driver not from the factories is ignored.
void set_status_poll_spawn_for_testing(TelescopeDriver& driver,
                                       std::function<std::thread(std::function<void()>)> spawn);
void set_motion_spawn_for_testing(TelescopeDriver& driver, std::function<std::thread(std::function<void()>)> spawn);
void set_pulse_guide_spawn_for_testing(TelescopeDriver& driver,
                                       std::function<std::thread(std::function<void()>)> spawn);

/// Test seam (issue #2699): replaces the thread factory of the slew stop slot, so a case can make the slew stop's
/// start fail. Call only while no start is in flight. A driver not from the factories is ignored.
void set_slew_stop_spawn_for_testing(TelescopeDriver& driver, std::function<std::thread(std::function<void()>)> spawn);
/// Test seam (issue #2651): `hook` runs on the thread of a non-zero MoveAxis, with the initiator lock released and the
/// axis's cap body not yet started, so a case can land a second MoveAxis on the axis in that window. Pass an empty
/// function to clear it, and release anything the hook blocks on first.
void set_move_axis_cap_before_start_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);
/// Test seam (issue #2966): runs with no driver lock held, in the AbortSlew stop check's start gap (`where` is
/// "before_start": the request is taken, the body not yet started) and before each status read of its body
/// ("read_status"). Pass an empty function to clear it. A driver not from the factories is ignored.
void set_abort_verify_hook_for_testing(TelescopeDriver& driver, std::function<void(const char*)> hook);
/// Whether the 8 s Slewing hold (decision 0022) is open now, on the driver's task clock. A Slewing read cannot tell
/// once the slew's own flag is down, so the clear sites that lower it too (a disconnect, a landing) are pinned here.
bool slew_hold_active_for_testing(TelescopeDriver& driver);
/// Whether the 8 s hold was cleared rather than left to expire. A lost link is declared only once its fault has
/// stood past util::kLinkStalenessBound (30 s), so the window has always expired by then and active() cannot show
/// the lost-link Disconnect's clear; this reads the deadline itself.
bool slew_hold_cleared_for_testing(TelescopeDriver& driver);
/// Runs `hook` on the Park or FindHome caller after the command's state write, before its body starts on the
/// operation slot; no driver lock is held. An empty hook removes it.
void set_motion_start_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);

/// Test seam (issue #4049): `hook` runs where a motion command or Unpark is about to wait for its turn behind another
/// motion command. Pass an empty function to clear it.
void set_before_initiator_lock_hook_for_testing(TelescopeDriver& driver, std::function<void()> hook);

} // namespace alpacacore::vendor::bisque
