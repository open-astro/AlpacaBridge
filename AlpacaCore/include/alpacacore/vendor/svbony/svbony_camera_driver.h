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
#include <alpacacore/vendor/svbony/svbony_sdk.h>

#include <functional>
#include <memory>
#include <optional>
#include <thread>

namespace alpacacore::vendor::svbony {

class SVBSDK;

/**
 * @brief Create an SVBONY camera driver by camera index (enumeration order).
 *
 * @param device_number Alpaca device number
 * @param camera_index SVBONY SDK camera index (0-based)
 * @return Unique pointer to camera driver
 */
std::unique_ptr<CameraDriver> create_svbony_camera(int device_number, int camera_index);

/**
 * @brief Test seam: as create_svbony_camera(), over an injected SVBONY SDK.
 *
 * @p sdk and @p clock must outlive the driver. Every driver wait and deadline
 * reads @p clock (decision 0005); tests pass a FakeTaskClock.
 */
std::unique_ptr<CameraDriver> create_svbony_camera(int device_number, int camera_index, SVBSDK& sdk,
                                                   util::TaskClock& clock = util::default_task_clock());

/// Test seam: replaces the thread factory of the driver's pulse-guide slot, so a case can make the drain's start
/// fail. Call only while no PulseGuide is in flight. `driver` must come from the factories above; anything else is
/// ignored.
void set_pulse_spawn_for_testing(CameraDriver& driver, std::function<std::thread(std::function<void()>)> spawn);

/// Test seam: reads and clears the loss stamp (decision 0009 rule 3); nullopt when no loss was stamped. `driver` must
/// come from the factories above (anything else throws std::bad_cast).
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(CameraDriver& driver);

} // namespace alpacacore::vendor::svbony
