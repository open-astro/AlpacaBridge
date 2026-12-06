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

#include <alpacacore/switch_driver.h>
#include <alpacacore/util/task_clock.h>

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>

namespace alpacacore::vendor::celestron {

/**
 * @brief Create a Celestron Smart DewHeater Controller 2x Switch driver on the controller's own USB port.
 *
 * The controller answers AUX frames as device 0xBB (identity) and 0x17 (its ports). It serves 20 fixed
 * switches: two dew heaters (power, aggression, mode, output, ring temperature), the 12 V output, the
 * controller's ambient and input sensors, and each heater's Regulate and Dew Margin (AlpacaBridge's opt-in
 * dew-point regulation). The port is opened at connect, so construction never touches the
 * bus; Connect checks the model and the port layout and refuses any other device.
 *
 * @param device_number Alpaca device number
 * @param port_path Serial port path (e.g. "/dev/serial/by-id/usb-..."); empty or "auto" means auto-detect at
 *                  connect
 */
std::unique_ptr<SwitchDriver> create_celestron_dew_heater_switch(int device_number, const std::string& port_path);

/// As above, with the clock the state poll waits on injected (tests pass a
/// FakeTaskClock so a poll tick is an advance(), not a sleep).
std::unique_ptr<SwitchDriver> create_celestron_dew_heater_switch(int device_number, const std::string& port_path,
                                                                 util::TaskClock& clock);

/// Test seam after a write receives its last wire acknowledgement and before the driver checks its session.
std::unique_ptr<SwitchDriver> create_celestron_dew_heater_switch(int device_number, const std::string& port_path,
                                                                 util::TaskClock& clock,
                                                                 std::function<void()> before_write_publish);

namespace detail {

/// Internal, exposed for tests only: a CGX transport error as the dew heater's operator reads it. The transport's
/// "Celestron CGX USB: " / "Celestron CGX TCP: " prefix becomes the driver's name; the name anywhere else in the text
/// is replaced in place.
std::string dew_heater_message(const std::string& message);

}  // namespace detail

/// How the configuration picks the controller's port.
enum class CelestronDewHeaterConnection : std::uint8_t {
    AutoDetect,  ///< an empty or "auto" port auto-detects at connect; any other is used as given
    Manual,      ///< the port is used as given and never auto-detected
};

/**
 * @brief As above, with the configuration's connection mode. Manual (Connection is Manual, connectionType
 * "serial") never scans: an empty or "auto" port refuses Connect with NotConnected naming portPath, with no open
 * attempt (a saved Manual entry with no port; the API refuses one). AutoDetect is the two-argument overload.
 */
std::unique_ptr<SwitchDriver> create_celestron_dew_heater_switch(int device_number, const std::string& port_path,
                                                                 CelestronDewHeaterConnection connection);

/// Test seam: reads and clears the loss stamp (decision 0009 rule 3); nullopt when no loss was stamped. `driver` must
/// come from the factories above (anything else throws std::bad_cast).
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(SwitchDriver& driver);

}  // namespace alpacacore::vendor::celestron
