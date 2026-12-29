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

// The remotealpaca ObservingConditions proxied device (decision 0023, issue #1753 slice 3): one ObservingConditions
// device of an upstream Alpaca server, served as a device of this server with this server's own device number and
// UniqueID. The getters answer from a polled snapshot of the upstream through util::PolledState (decision 0010) and
// never wait on it (decision 0016); the poll's link health follows decision 0009 with a loss bound of
// max(util::kLinkStalenessBound, 3 x poll period), and a refused connection is a lost link at once. The upstream's
// ErrorNumber and ErrorMessage pass through unchanged, after its host (decision 0023 rule 5); an upstream that is this
// server is refused at configure and at Connect (rule 4).

#include <alpacacore/observingconditions_driver.h>
#include <alpacacore/util/http_client.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/remotealpaca/remote_device_config.h>
#include <alpacacore/vendor/remotealpaca/self_loop.h>

#include <functional>
#include <memory>
#include <optional>
#include <thread>

namespace alpacacore::vendor::remotealpaca {

// The ObservingConditions device's configuration is the one every proxied device takes.
using RemoteObservingConditionsConfig = RemoteDeviceConfig;

// Throws AlpacaException(InvalidValue) for a malformed host, a port outside 1 to 65535, a negative upstream device
// number or a poll period outside 1 to 60 seconds. Touches no network. `self` answers this server's listening
// addresses at each Connect (decision 0023 rule 4); empty means no check.
std::unique_ptr<ObservingConditionsDriver> create_remotealpaca_observingconditions(
    int device_number, const RemoteObservingConditionsConfig& config, ServerAddressSource self = {});

/**
 * @brief As above, calling the upstream through `http` and polling on `clock` (test seams, decisions 0015 and 0005).
 *
 * The production overload passes util::make_curl_http_client() and the real task clock. `http` is called from the
 * connect thread, the poll and the command bodies, one call at a time per driver; the clock must outlive the driver.
 */
std::unique_ptr<ObservingConditionsDriver> create_remotealpaca_observingconditions(
    int device_number, const RemoteObservingConditionsConfig& config, std::shared_ptr<util::HttpClient> http,
    ServerAddressSource self, util::TaskClock& clock);

// Test seam: while paused the poll keeps its period and samples nothing, so the frame ages without a failed poll
// (the contract sweep's stale-frame case). No effect on a driver of another type.
void set_poll_paused_for_testing(ObservingConditionsDriver& driver, bool paused);

// Test seam: reads and clears the loss stamp (decision 0009 rule 3); nullopt when no loss was stamped. `driver` must
// come from the factories above (anything else throws std::bad_cast).
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(ObservingConditionsDriver& driver);

// Test seam: replaces the thread factory of the state poll's slot, so a case can make the poll's start at Connect fail.
// Set it while no Connect runs. No effect on a driver of another type.
void set_poll_spawn_for_testing(ObservingConditionsDriver& driver,
                                std::function<std::thread(std::function<void()>)> spawn);

// Runs `hook` inside each AveragePeriod and Refresh body, after its PUT and before the body touches driver state, so a
// test can hold a body there. Set it while no command runs.
void set_command_hook_for_testing(ObservingConditionsDriver& driver, std::function<void()> hook);

// Runs `hook` in the AveragePeriod caller after its NotConnected check, before its body starts, so a test can hold a
// caller that passed the check while a Disconnect and a Connect run. Set it while no command runs.
void set_caller_hook_for_testing(ObservingConditionsDriver& driver, std::function<void()> hook);

// Runs `hook` in each AveragePeriod and Refresh caller after its body has ended, before the caller answers, so a test
// can run a Disconnect and a Connect there (#2456). Set it while no command runs.
void set_command_done_hook_for_testing(ObservingConditionsDriver& driver, std::function<void()> hook);

// Runs `hook` in an AveragePeriod or Refresh caller that finds an earlier command still running, before it waits for
// it (commands reach the upstream in caller order), so a test knows the caller is waiting. Set it while no command
// runs.
void set_command_waiting_hook_for_testing(ObservingConditionsDriver& driver, std::function<void()> hook);

// Runs `hook` in a Disconnect once no command can send, before the Disconnect joins the command slot, so a test knows a
// command body that runs from then on is refused. Set it while no Disconnect runs.
void set_disconnect_hook_for_testing(ObservingConditionsDriver& driver, std::function<void()> hook);

}  // namespace alpacacore::vendor::remotealpaca
