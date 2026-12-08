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
#include <alpacacore/vendor/primalucelab/primalucelab_protocol_wrapper.h>

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <thread>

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

/// Test seam (#2942): replaces the thread a GIOTTO driver's connect and disconnect tasks run on. Set it before the
/// first connect. Other drivers are left alone.
void set_giotto_connection_spawn_for_testing(CoverCalibratorDriver& driver,
                                             std::function<std::thread(std::function<void()>)> spawn);

/// Test seam (decision 0009 rule 3): the loss time a GIOTTO driver stamped, cleared by the read. Nullopt when no loss
/// was stamped since the last Connect or read.
std::optional<util::TaskClock::clock::time_point> consume_primalucelab_giotto_link_lost_at_for_testing(
    CoverCalibratorDriver& driver);

}  // namespace alpacacore::vendor::primalucelab
