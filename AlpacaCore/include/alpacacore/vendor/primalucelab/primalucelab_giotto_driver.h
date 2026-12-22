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

#include <alpacacore/catalog/attached_devices.h>
#include <alpacacore/covercalibrator_driver.h>
#include <alpacacore/util/connection_resolver.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/test_seams.h>
#include <alpacacore/vendor/primalucelab/primalucelab_protocol_wrapper.h>

#include <memory>
#include <optional>
#include <string>

namespace alpacacore::vendor::primalucelab {

/**
 * @brief PrimaLuceLab GIOTTO flat field panel on a configured port: a CoverCalibrator with a calibrator and no cover
 * (an ALTO cover motor is its own device on its own port).
 *
 * @param device_number Alpaca device number
 * @param serial_port   Serial port path (e.g. "/dev/ttyUSB0")
 * @param clock         Clock for the state poll (tests pass a FakeTaskClock)
 */
std::unique_ptr<CoverCalibratorDriver> create_primalucelab_giotto(int device_number, const std::string& serial_port,
                                                                  util::TaskClock& clock = util::default_task_clock());

/// The GIOTTO found at connect: the @p giotto_index-th (0-based) GIOTTO the scan finds.
std::unique_ptr<CoverCalibratorDriver> create_primalucelab_giotto_by_index(
    int device_number, int giotto_index, util::TaskClock& clock = util::default_task_clock());

/// Test seam (serial-autodetect rules): the port comes from @p resolver at connect.
std::unique_ptr<CoverCalibratorDriver> create_primalucelab_giotto_deferred(
    int device_number, util::ConnectionResolver<PrimaLuceConnectionConfig> resolver,
    util::TaskClock& clock = util::default_task_clock());

/// The scan body of the by-index factory: the port of the @p giotto_index-th GIOTTO found. NotConnected when the scan
/// finds none, InvalidValue for an index past the units found.
PrimaLuceConnectionConfig resolve_primalucelab_giotto_by_index(int giotto_index,
                                                               const catalog::AttachedDeviceRoots& roots = {});

/// Test seams of the GIOTTO (issue #3888).
struct PrimaLuceGiottoSeams {
    /// The thread a connect or disconnect task runs on. A spawn that holds the task before it runs lets a case queue a
    /// Disconnect against a Connect still in flight. Set it before the first connect or disconnect.
    util::TestSpawn connection_spawn;
};

/// The seams of a GIOTTO driver from the factories above, valid for its lifetime. Throws std::bad_cast on any other
/// driver.
PrimaLuceGiottoSeams& giotto_seams_for_testing(CoverCalibratorDriver& driver);

/// Test seam (decision 0009 rule 3): the loss time a GIOTTO driver stamped, cleared by the read. Nullopt when no loss
/// was stamped since the last Connect or read.
std::optional<util::TaskClock::clock::time_point> consume_primalucelab_giotto_link_lost_at_for_testing(
    CoverCalibratorDriver& driver);

}  // namespace alpacacore::vendor::primalucelab
