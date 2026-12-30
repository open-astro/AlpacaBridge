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
#include <alpacacore/rotator_driver.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/test_seams.h>

#include <memory>
#include <optional>
#include <string>

namespace alpacacore::vendor::wandererastro {

/**
 * @brief Create a WandererRotator Mini (V1/V2) or Lite V2 rotator driver via serial port.
 *
 * The WandererRotator is a worm-drive camera rotator controlled over a
 * CH340 USB-serial link at 19200 baud (DC power is separate).
 *
 * @param device_number Alpaca device number
 * @param serial_port Serial port path (e.g., "/dev/ttyUSB0")
 * @param baud_rate Serial baud rate (default 19200)
 * @return Unique pointer to rotator driver
 */
std::unique_ptr<RotatorDriver> create_wandererastro_rotator(int device_number, const std::string& serial_port,
                                                            int baud_rate = 19200,
                                                            util::TaskClock& clock = util::default_task_clock());

/**
 * @brief Create a WandererRotator driver by auto-detecting the serial port.
 *
 * Scans CH340/CH341 USB-serial adapters and probes each with the rotator
 * handshake. The rotator_index selects which detected rotator to use (0-based).
 *
 * @param device_number Alpaca device number
 * @param rotator_index 0-based index into the list of detected rotators
 * @param roots Device and sysfs roots for serial discovery
 * @return Unique pointer to rotator driver
 */
std::unique_ptr<RotatorDriver> create_wandererastro_rotator_by_index(int device_number, int rotator_index = 0,
                                                                     const catalog::AttachedDeviceRoots& roots = {});

/// Test seam: reads and clears the loss stamp (decision 0009 rule 3); nullopt when no loss was stamped. `driver` must
/// come from the factories above (anything else throws std::bad_cast).
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(RotatorDriver& driver);

/// Test seams of the WandererRotator (issue #3888).
struct WandererRotatorSeams {
    /// The thread a connect or disconnect task runs on. A spawn that holds the task before it runs lets a case queue a
    /// Disconnect against a Connect still in flight. Set it before the first connect or disconnect.
    util::TestSpawn connection_spawn;
    /// The thread a move's monitor runs on, so a case can refuse it. Set it before the first move.
    util::TestSpawn monitor_spawn;
    /// In every member that reads or uses the angle, on the calling thread between its link check and its state read,
    /// so a case can clear the state in that window. Sync, Reverse and Move hold the command lock here: the hook may
    /// read or disconnect the driver, not command it.
    util::TestHook<void()> link_checked;
};

/// The seams of a driver from the factories above, valid for its lifetime. Throws std::bad_cast on any other driver.
WandererRotatorSeams& seams_for_testing(RotatorDriver& driver);

}  // namespace alpacacore::vendor::wandererastro
