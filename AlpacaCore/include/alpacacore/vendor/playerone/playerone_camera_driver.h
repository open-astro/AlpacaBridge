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
#include <alpacacore/util/test_seams.h>
#include <alpacacore/vendor/playerone/playerone_sdk_wrapper.h>

#include <chrono>
#include <memory>
#include <optional>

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

/// Test seams of the Player One camera (issue #3888): each field is one hook point or one slot's thread factory. Empty
/// in production.
struct PlayerOneCameraSeams {
    /// In pulse_guide(), between its connection check and its locked section, on the calling thread with no driver
    /// lock held, so a case can lose the link there (#3639).
    util::TestHook<void()> pulse_gap;
    /// On a disconnect just before its SDK exposure stop, on the disconnecting thread, with transition_mutex_ held and
    /// mutex_ free, so a hook must not connect or disconnect (#3571). The destructor's disconnect runs it too, inside
    /// its catch.
    util::TestHook<void()> before_disconnect_stop;
    /// The same, just after the SDK exposure stop.
    util::TestHook<void()> after_disconnect_stop;
    /// The pulse-guide timer slot, so a case can make the timer's start fail (#2886). Set it before the first
    /// PulseGuide.
    util::TestSpawn pulse_spawn;
};

/// The seams of a camera from the factories above, valid for its lifetime. Throws std::bad_cast on any other driver.
PlayerOneCameraSeams& seams_for_testing(CameraDriver& driver);

/// Test seam (issue #3254): reads and clears the loss stamp (decision 0009 rule 3) of a driver from the factories.
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(CameraDriver& driver);

}  // namespace alpacacore::vendor::playerone
