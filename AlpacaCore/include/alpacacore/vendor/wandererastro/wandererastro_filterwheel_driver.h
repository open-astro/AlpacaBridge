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
#include <alpacacore/filterwheel_driver.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/test_seams.h>

#include <memory>
#include <optional>
#include <string>

namespace alpacacore::vendor::wandererastro {

/**
 * @brief Create a Wanderer filter wheel (SFW50 / SFW50S / SFW36S) driver via serial port.
 *
 * All Wanderer filter wheels are 8-slot devices controlled over a CH340
 * USB-serial link at 19200 baud (12 V DC power is separate from USB).
 *
 * @param device_number Alpaca device number
 * @param serial_port Serial port path (e.g., "/dev/ttyUSB0")
 * @param baud_rate Serial baud rate (default 19200)
 * @param clock Clock for the link-health silence check (tests pass a FakeTaskClock)
 * @return Unique pointer to filter wheel driver
 */
std::unique_ptr<FilterWheelDriver> create_wandererastro_filterwheel(
    int device_number, const std::string& serial_port, int baud_rate = 19200,
    util::TaskClock& clock = util::default_task_clock());

/**
 * @brief Create a Wanderer filter wheel driver by auto-detecting the serial port.
 *
 * Scans CH340/CH341 USB-serial adapters and listens on each for the wheel's
 * streamed status. The filterwheel_index selects which detected wheel to use
 * (0-based).
 *
 * @param device_number Alpaca device number
 * @param filterwheel_index 0-based index into the list of detected wheels
 * @param roots Device and sysfs roots for serial discovery
 * @return Unique pointer to filter wheel driver
 */
std::unique_ptr<FilterWheelDriver> create_wandererastro_filterwheel_by_index(
    int device_number, int filterwheel_index = 0, const catalog::AttachedDeviceRoots& roots = {});

/// Test seam: reads and clears the loss stamp (decision 0009 rule 3); nullopt when no loss was stamped. `driver` must
/// come from the factories above (anything else throws std::bad_cast).
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(FilterWheelDriver& driver);

/// Test seams of the WandererAstro SFW wheel (issue #3888). Empty in production.
struct WandererFilterWheelSeams {
    /// In a Position write, on the calling thread between its link check and its status read, with no driver lock
    /// held, so a case can make the link fault in that window (#3371).
    util::TestHook<void()> move_link_checked;
    /// The thread a connect or disconnect task runs on. A spawn that holds the task before it runs lets a case queue a
    /// Disconnect against a Connect still in flight. Set it before the first connect or disconnect.
    util::TestSpawn connection_spawn;
    /// The thread the wheel's reader runs on, so a case can refuse it. Set it before the first connect.
    util::TestSpawn reader_spawn;
};

/// The seams of a driver from the factories above, valid for its lifetime. Throws std::bad_cast on any other driver.
WandererFilterWheelSeams& seams_for_testing(FilterWheelDriver& driver);

}  // namespace alpacacore::vendor::wandererastro
