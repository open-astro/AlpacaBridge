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

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <thread>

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

/// Test seam: the thread the connection task runs on (AsyncConnectable::set_connection_spawn_for_testing). A spawn
/// that holds the task before it runs lets a case queue a Disconnect against a Connect still in flight. Set it before
/// the first connect or disconnect. `driver` must come from the factories above (std::bad_cast otherwise).
void set_connection_spawn_for_testing(FilterWheelDriver& driver,
                                      std::function<std::thread(std::function<void()>)> spawn);

/// Test seam (#3371): runs in a Position write between its link check and its status read, with no driver lock held, so
/// a case can make the link fault in that window. Pass an empty function to clear it; set it while no write runs.
/// `driver` must come from the factories above (std::bad_cast otherwise).
void set_move_link_checked_hook_for_testing(FilterWheelDriver& driver, std::function<void()> hook);

}  // namespace alpacacore::vendor::wandererastro
