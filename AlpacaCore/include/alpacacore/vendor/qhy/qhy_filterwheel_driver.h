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

#include <alpacacore/filterwheel_driver.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/qhy/qhy_sdk_wrapper.h>

#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <thread>

namespace alpacacore::vendor::qhy {

/**
 * @brief Create a QHY integrated CFW (color filter wheel) driver by camera ID.
 *
 * The miniCam8M and similar QHY cameras have a filter wheel controlled
 * through the SAME physical USB handle as the camera itself, rather than a
 * separately enumerable device. This driver shares that handle with the
 * paired QHY camera driver via QHYSDKWrapper's reference-counted
 * open_camera()/close_camera() -- the two can connect/disconnect
 * independently while the physical camera stays open as long as either one
 * needs it.
 *
 * @param device_number Alpaca device number
 * @param camera_id QHY SDK camera ID string (same ID as the paired camera)
 * @return Unique pointer to filter wheel driver
 */
std::unique_ptr<FilterWheelDriver> create_qhy_filterwheel(int device_number, const std::string& camera_id);

/**
 * @brief Create a QHY integrated CFW driver by camera index (enumeration order).
 *
 * @param device_number Alpaca device number
 * @param camera_index QHY SDK camera index (0-based; same index as the paired camera)
 * @return Unique pointer to filter wheel driver
 */
std::unique_ptr<FilterWheelDriver> create_qhy_filterwheel_by_index(int device_number, int camera_index);

/**
 * @brief Test overloads taking an explicit SDK seam (issue #321).
 *
 * The default overloads above pass QHYSDKWrapper::instance(). These let a test
 * inject a FakeQHYSDK instead — the only way to reach this driver's connect
 * path, since the real SDK cannot initialise on a USB-less host.
 *
 * The SDK reference MUST outlive the returned driver.
 */
std::unique_ptr<FilterWheelDriver> create_qhy_filterwheel(int device_number, const std::string& camera_id, QHYSDK& sdk);
std::unique_ptr<FilterWheelDriver> create_qhy_filterwheel_by_index(int device_number, int camera_index, QHYSDK& sdk);

/// As the by-id test overload, with an injected util::TaskClock (decision
/// 0005) that times a wheel at rest on a non-target slot, so a test can span
/// the settle time with FakeTaskClock::advance() instead of sleeping. The
/// clock MUST outlive the returned driver.
std::unique_ptr<FilterWheelDriver> create_qhy_filterwheel(int device_number, const std::string& camera_id, QHYSDK& sdk,
                                                          util::TaskClock& clock);

/// Test seam: reads and clears the integrated wheel's loss stamp (decision 0009 rule 3); nullopt when no loss was
/// stamped. `driver` must come from the factories above (anything else throws std::bad_cast).
std::optional<util::TaskClock::clock::time_point> consume_integrated_wheel_link_lost_at_for_testing(
    FilterWheelDriver& driver);

/// Test seam: replaces the thread factory of the slot that releases the shared handle after an idle pull (issue #3526),
/// so a case can refuse the thread. Call before the loss. `driver` as above.
void set_integrated_wheel_release_spawn_for_testing(FilterWheelDriver& driver,
                                                    std::function<std::thread(std::function<void()>)> spawn);

}  // namespace alpacacore::vendor::qhy
