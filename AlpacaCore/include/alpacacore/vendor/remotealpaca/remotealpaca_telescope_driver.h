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

// The remotealpaca Telescope proxied device (decision 0023, issue #1753 slice 5, #2710): the Telescope device of an
// upstream Alpaca server, served as a device of this server with this server's own device number and UniqueID. The
// configuration, self-loop, Connect, snapshot, link-loss and pass-through rules are the ObservingConditions device's
// (remotealpaca_observingconditions_driver.h). The position, motion and clock members are served from the polled frame;
// the capabilities, rates, site, optics and targets are read at Connect and written through by this server's writes;
// the commands are forwarded in the command slot. AbortSlew and MoveAxis(axis, 0) are forwarded even while the link
// is faulted, a MoveAxis this server sent is capped at util::kMaxMoveAxisDuration, and a Connect after a link lost
// while this server's GoTo or MoveAxis ran stops the mount first (util::RelinkMotionStop).

#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/http_client.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/test_seams.h>
#include <alpacacore/vendor/remotealpaca/remote_device_config.h>
#include <alpacacore/vendor/remotealpaca/self_loop.h>

#include <memory>

namespace alpacacore::vendor::remotealpaca {

// Throws AlpacaException(InvalidValue) for a malformed host, a port outside 1 to 65535, a negative upstream device
// number or a poll period outside 1 to 60 seconds. Touches no network. `self` answers this server's listening
// addresses at each Connect (decision 0023 rule 4); empty means no check.
std::unique_ptr<TelescopeDriver> create_remotealpaca_telescope(int device_number, const RemoteDeviceConfig& config,
                                                               ServerAddressSource self = {});

/**
 * @brief As above, calling the upstream through `http` and polling on `clock` (test seams, decisions 0015 and 0005).
 *
 * The production overload passes util::make_curl_http_client() and the real task clock. `http` is called from the
 * connect thread, the poll, the command bodies and the MoveAxis cap bodies, one call at a time per driver; the clock
 * must outlive the driver.
 */
std::unique_ptr<TelescopeDriver> create_remotealpaca_telescope(int device_number, const RemoteDeviceConfig& config,
                                                               std::shared_ptr<util::HttpClient> http,
                                                               ServerAddressSource self, util::TaskClock& clock);

// Test seam: while paused the poll keeps its period and samples nothing, so the frame ages without a failed poll
// (the contract sweep's stale-frame case). No effect on a driver of another type.
void set_poll_paused_for_testing(TelescopeDriver& driver, bool paused);

/// Test seams of the proxied Telescope (issue #3888). Empty in production.
struct RemoteAlpacaTelescopeSeams {
    /// On the command slot's thread, first inside each command body, before its first upstream call, so a test can
    /// hold a body before anything reaches the upstream. No state lock is held; the command's caller holds the command
    /// order lock.
    util::TestHook<void()> command;
    /// In a command's caller that finds an earlier command still running, before it waits for it (commands reach the
    /// upstream in caller order), with no lock held, so a test knows the caller is waiting.
    util::TestHook<void()> command_waiting;
    /// In a Disconnect once no command but a stop can send, before it joins the poll and the command slot, with
    /// transition_mutex_ held and no other driver lock, so a test knows a command body that runs from then on is
    /// refused.
    util::TestHook<void()> disconnect;
    /// The command slot, so a case can make a command's start fail (a Disconnect's jog stops, for one). Set it while
    /// no command runs.
    util::TestSpawn command_spawn;
    /// The three MoveAxis cap slots, one per axis, so a case can make a cap's start fail. Set it while no MoveAxis
    /// runs.
    util::TestSpawn move_axis_cap_spawn;
};

/// The seams of a driver from the factories above, valid for its lifetime. Throws std::bad_cast on any other driver.
RemoteAlpacaTelescopeSeams& seams_for_testing(TelescopeDriver& driver);

}  // namespace alpacacore::vendor::remotealpaca
