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

#include <chrono>
#include <functional>
#include <string>
#include <vector>

namespace alpacacore::vendor::celestron {

/// What a probe read from a Celestron Smart DewHeater Controller.
struct CelestronDewHeaterInfo {
    std::string port_path;
    std::string firmware;  ///< e.g. "1.1.1270"; empty when the version reply was too short to decode
    int model = 0;         ///< 1 = 2x
};

/**
 * @brief Whether a Celestron Smart DewHeater Controller 2x answers on @p port_path.
 *
 * Opens the port through util::SerialLink with a probe claim (owner "Celestron dew heater") for the probe's
 * duration only, and sends GET_VERSION then GET_MODEL to AUX device 0xBB, nothing else. A reply must come from 0xBB
 * to 0x21 with the same command within 300 ms, and the model must be 1. A CGX mount or focus motor has no device
 * at 0xBB and stays silent. Fills @p info on success.
 */
bool probe_celestron_dew_heater_port(const std::string& port_path, CelestronDewHeaterInfo& info);

/**
 * @brief The ports a Celestron Smart DewHeater Controller answers on, in scan order.
 *
 * Candidates: /dev/serial/by-id names containing "Celestron", plus raw ttyUSB and ttyACM ports whose USB
 * descriptor matches celestron_dew_heater_usb_tokens(), deduped by canonical path. A port another connected device
 * holds is skipped unopened; a port a connected dew heater holds is listed at its scan position without a probe.
 * The free candidates are probed concurrently. Returns canonical paths.
 */
std::vector<std::string> enumerate_celestron_dew_heater_ports(const catalog::AttachedDeviceRoots& roots = {});

/// The USB descriptor tokens of the controller's port: vendor 15a2 (shared with the CGX mount) and manufacturer
/// "Celestron". The catalog registers the same list as the switch's USB identity.
const std::vector<std::string>& celestron_dew_heater_usb_tokens();

/// The driver calls the whole-scan test hook when set, otherwise it scans @p roots.
std::vector<std::string> scan_celestron_dew_heater_ports(const catalog::AttachedDeviceRoots& roots = {});

/// Test seams: on_probe sees each port path before its probe opens it; enumerate replaces the driver's scan; now
/// replaces the clock of a probe's reply deadline.
struct CelestronDewHeaterScanHooks {
    std::function<void(const std::string&)> on_probe;
    std::function<std::vector<std::string>()> enumerate;
    std::function<std::chrono::steady_clock::time_point()> now;
};
void set_celestron_dew_heater_scan_hooks_for_testing(CelestronDewHeaterScanHooks hooks);

}  // namespace alpacacore::vendor::celestron
