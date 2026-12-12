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
#include <alpacacore/util/task_clock.h>

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <thread>

namespace alpacacore::vendor::wandererastro {

/**
 * @brief Create a WandererCover V4 CoverCalibrator driver via serial port.
 *
 * The WandererCover V4 (Pro / EC / EC-IR) is a motorized dust cover combined
 * with an EL flat panel, controlled over a CH340 USB-serial link at 19200 baud.
 *
 * @param device_number Alpaca device number
 * @param serial_port Serial port path (e.g., "/dev/ttyUSB0")
 * @param baud_rate Serial baud rate (default 19200)
 * @param clock Clock for the link-health silence check (tests pass a FakeTaskClock)
 * @return Unique pointer to CoverCalibrator driver
 */
std::unique_ptr<CoverCalibratorDriver> create_wandererastro_covercalibrator(
    int device_number, const std::string& serial_port, int baud_rate = 19200,
    util::TaskClock& clock = util::default_task_clock());

/**
 * @brief Create a WandererCover V4 driver by auto-detecting the serial port.
 *
 * Scans CH340/CH341 USB-serial adapters and listens for the WandererCover
 * status stream. The cover_index selects which detected cover to use (0-based).
 *
 * @param device_number Alpaca device number
 * @param cover_index 0-based index into the list of detected covers
 * @param roots Where the connect scans (default: the real /dev and sysfs; tests pass a fake tree)
 * @return Unique pointer to CoverCalibrator driver
 */
std::unique_ptr<CoverCalibratorDriver> create_wandererastro_covercalibrator_by_index(
    int device_number, int cover_index = 0, const catalog::AttachedDeviceRoots& roots = {});

/// Test seam: reads and clears the loss stamp (decision 0009 rule 3); nullopt when no loss was stamped. `driver` must
/// come from the factories above (anything else throws std::bad_cast).
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(CoverCalibratorDriver& driver);

/// Test seam: the thread the connection task runs on (AsyncConnectable::set_connection_spawn_for_testing). A spawn
/// that holds the task before it runs lets a case queue a Disconnect against a Connect still in flight. Set it before
/// the first connect or disconnect. `driver` must come from the factories above (std::bad_cast otherwise).
void set_connection_spawn_for_testing(CoverCalibratorDriver& driver,
                                      std::function<std::thread(std::function<void()>)> spawn);

}  // namespace alpacacore::vendor::wandererastro
