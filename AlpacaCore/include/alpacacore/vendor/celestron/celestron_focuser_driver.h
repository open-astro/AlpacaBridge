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

#include <alpacacore/focuser_driver.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/test_seams.h>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>

namespace alpacacore::vendor::celestron {

/**
 * @brief Create a Celestron Focus Motor driver on the motor's own USB port (issue #896).
 *
 * The motor speaks AUX frames at 9600 baud (device 0x12). The port is opened at
 * connect, so construction succeeds while the motor is absent. An uncalibrated
 * motor connects but refuses Position, MaxStep and Move until the Calibrate
 * action has run (actions Calibrate, AbortCalibration, CalibrationStatus).
 *
 * @param device_number Alpaca device number
 * @param port_path Serial port path (e.g. "/dev/serial/by-id/usb-...")
 */
std::unique_ptr<FocuserDriver> create_celestron_focuser(int device_number, const std::string& port_path);

/// As above, with the clock the state poll waits on injected (tests pass a
/// FakeTaskClock so a poll tick is an advance(), not a sleep).
std::unique_ptr<FocuserDriver> create_celestron_focuser(int device_number, const std::string& port_path,
                                                        util::TaskClock& clock);

/// Where the `calibration_start` seam runs: before the Calibrate action takes the calibration command lock, or before
/// it publishes the started calibration.
enum class FocuserCalibrationStartStep : std::uint8_t { BeforeCommandLock, BeforePublication };

/// The test seams of one Celestron focuser driver, reached through seams_for_testing(); empty in production.
struct CelestronFocuserSeams {
    /// In the Calibrate action, at each step above. BeforeCommandLock runs with no driver lock held; BeforePublication
    /// runs with calibration_command_mutex_ held, after the wire exchange has released its lock.
    util::TestHook<void(FocuserCalibrationStartStep)> calibration_start;
    /// In halt(), after the stop went out and before the driver state is written; calibration_command_mutex_ held.
    util::TestHook<void()> halt_sent;
};

/// The seams of a driver from the factories above, valid for its lifetime. Throws std::bad_cast on any other driver.
CelestronFocuserSeams& seams_for_testing(FocuserDriver& driver);

/// Test seam: reads and clears the loss stamp (decision 0009 rule 3); nullopt when no loss was stamped. `driver` must
/// come from the factories above (anything else throws std::bad_cast).
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(FocuserDriver& driver);

}  // namespace alpacacore::vendor::celestron
