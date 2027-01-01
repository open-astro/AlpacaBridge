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

#include <alpacacore/covercalibrator_driver.h>
#include <alpacacore/util/connection_resolver.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/test_seams.h>
#include <alpacacore/vendor/alnitak/alnitak_protocol_wrapper.h>

#include <memory>
#include <optional>
#include <string>

namespace alpacacore::vendor::alnitak {

/**
 * @brief A flat panel or dust cover that speaks the Alnitak generic commands, on a configured port.
 *
 * The product id read at connect says whether it has a cover, a light or both.
 *
 * @param device_number Alpaca device number
 * @param serial_port   Serial port path (e.g. "/dev/ttyACM0")
 * @param clock         Clock for the state poll and the cover-move timing (tests pass a FakeTaskClock)
 */
std::unique_ptr<CoverCalibratorDriver> create_alnitak_covercalibrator(
    int device_number, const std::string& serial_port, util::TaskClock& clock = util::default_task_clock());

/// The device found at connect: the @p panel_index-th (0-based) one the scan finds.
std::unique_ptr<CoverCalibratorDriver> create_alnitak_covercalibrator_by_index(int device_number, int panel_index);

/// Test seam (serial-autodetect rules): the connection settings come from @p resolver at connect.
std::unique_ptr<CoverCalibratorDriver> create_alnitak_covercalibrator_deferred(
    int device_number, util::ConnectionResolver<AlnitakConnectionConfig> resolver,
    util::TaskClock& clock = util::default_task_clock());

/// The scan body of the by-index factory: the port of the @p panel_index-th device found.
AlnitakConnectionConfig resolve_alnitak_by_index(int panel_index, const catalog::AttachedDeviceRoots& roots = {});

/// Test seam (decision 0009 rule 3): reads and clears when the link was last lost, on the driver's task clock.
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(CoverCalibratorDriver& driver);

/// Test seams of the Alnitak devices (issue #3887).
struct AlnitakCoverCalibratorSeams {
    /// The thread a connect or disconnect task runs on. Set it before the first connect or disconnect.
    util::TestSpawn connection_spawn;
    /// On a cover or light command's thread, holding the command lock only, before the last check that no Disconnect
    /// came in.
    util::TestHook<void()> before_send;
};

/// The seams of a driver from the factories above, valid for its lifetime. Throws std::bad_cast on any other driver.
AlnitakCoverCalibratorSeams& seams_for_testing(CoverCalibratorDriver& driver);

}  // namespace alpacacore::vendor::alnitak
