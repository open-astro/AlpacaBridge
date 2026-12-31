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

#include <alpacacore/rotator_driver.h>
#include <alpacacore/util/connection_resolver.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/test_seams.h>
#include <alpacacore/vendor/pegasusastro/pegasusastro_falcon_protocol_wrapper.h>

#include <memory>
#include <optional>
#include <string>

namespace alpacacore::vendor::pegasusastro {

/**
 * @brief Pegasus Astro Falcon Rotator v2 on a configured USB port.
 *
 * @param device_number Alpaca device number
 * @param serial_port   Serial port path (e.g. "/dev/ttyACM0")
 * @param clock         Clock for the state poll and the move timing (tests pass a FakeTaskClock)
 */
std::unique_ptr<RotatorDriver> create_pegasusastro_rotator(int device_number, const std::string& serial_port,
                                                           util::TaskClock& clock = util::default_task_clock());

/// The rotator found at connect: the @p rotator_index-th (0-based) unit the scan finds.
std::unique_ptr<RotatorDriver> create_pegasusastro_rotator_by_index(int device_number, int rotator_index);

/// Test seam (serial-autodetect rules): the port comes from @p resolver at connect.
std::unique_ptr<RotatorDriver> create_pegasusastro_rotator_deferred(
    int device_number, util::ConnectionResolver<FalconConnectionConfig> resolver,
    util::TaskClock& clock = util::default_task_clock());

/// The scan body of the by-index factory: the port of the @p rotator_index-th unit found.
FalconConnectionConfig resolve_falcon_by_index(int rotator_index);

/// Test seam (decision 0009 rule 3): reads and clears when the link was last lost, on the driver's task clock.
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(RotatorDriver& driver);

/// Test seams of the Falcon rotator.
struct FalconRotatorSeams {
    /// The thread a connect or disconnect task runs on. Set it before the first connect or disconnect.
    util::TestSpawn connection_spawn;
    /// On a move's thread before it waits for the command lock, once a Halt or a Disconnect can cancel it.
    util::TestHook<void()> move_before_lock;
    /// On a move's thread under the wire lock, before the last check that no Halt or Disconnect cancelled the move.
    util::TestHook<void()> move_before_send;
    /// On a move's thread once the unit has answered and the wire lock is free, before the driver records the move.
    util::TestHook<void()> move_after_send;
};

/// The seams of a driver from the factories above, valid for its lifetime. Throws std::bad_cast on any other driver.
FalconRotatorSeams& seams_for_testing(RotatorDriver& driver);

}  // namespace alpacacore::vendor::pegasusastro
