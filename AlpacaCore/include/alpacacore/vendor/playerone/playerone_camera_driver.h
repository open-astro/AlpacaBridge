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

#include <alpacacore/camera_driver.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/playerone/playerone_sdk_wrapper.h>

#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <thread>

namespace alpacacore::vendor::playerone {

/**
 * @brief Create a Player One camera driver by camera index (enumeration order).
 *
 * @param device_number Alpaca device number
 * @param camera_index Player One SDK camera index (0-based)
 * @return Unique pointer to camera driver
 */
std::unique_ptr<CameraDriver> create_playerone_camera(int device_number, int camera_index);

// Injectable SDK overload for hardware-free camera-driver tests. `sdk` must
// outlive the returned driver.
std::unique_ptr<CameraDriver> create_playerone_camera(
    int device_number, int camera_index, PlayerOneSDK& sdk,
    std::chrono::steady_clock::duration completion_grace = std::chrono::seconds(15),
    util::TaskClock& clock = util::default_task_clock());

/// Test seam (issue #2886): replaces the thread factory of the pulse-guide timer slot, so a case can make the timer's
/// start fail. Call before the first PulseGuide. A driver not from the factories is ignored.
void set_pulse_spawn_for_testing(CameraDriver& driver, std::function<std::thread(std::function<void()>)> spawn);

/// Test seam (issue #3254): reads and clears the loss stamp (decision 0009 rule 3) of a driver from the factories.
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(CameraDriver& driver);

/// Test seam (issue #3639): runs between PulseGuide's connection check and its locked section, so a case can lose the
/// link there. Call before the first PulseGuide.
void set_pulse_gap_for_testing(CameraDriver& driver, std::function<void()> gap);

/// Test seam (issue #3571): runs `before_stop` and `after_stop` on a disconnect just before and just after its SDK
/// exposure stop, on the disconnecting thread with `mutex_` not held but the transition lock held, so a hook must not
/// connect or disconnect. Set before the disconnect.
void set_disconnect_stop_gaps_for_testing(CameraDriver& driver, std::function<void()> before_stop,
                                          std::function<void()> after_stop);

}  // namespace alpacacore::vendor::playerone
