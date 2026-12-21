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

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <thread>

namespace alpacacore::vendor::touptek {

class ToupTekSDK;  // fault-injection seam (touptek_sdk_wrapper.h, issue #104)

/**
 * @brief Create a ToupTek camera driver by camera index (enumeration order).
 *
 * @param device_number Alpaca device number
 * @param camera_index ToupTek SDK camera index (0-based)
 * @return Unique pointer to camera driver
 */
std::unique_ptr<CameraDriver> create_touptek_camera(int device_number, int camera_index);

// Test seam: identical driver wired to an injected SDK implementation.
std::unique_ptr<CameraDriver> create_touptek_camera(int device_number, int camera_index, ToupTekSDK& sdk,
                                                    util::TaskClock& clock = util::default_task_clock());

/**
 * The identity a ToupTek-family camera presents. OEM brands (Altair) run this
 * same driver over their own copy of the SDK and differ only in these strings.
 */
struct ToupCameraBranding {
    std::string label;             // "ToupTek": names, descriptions, log tag, refusal text
    std::string unique_id_prefix;  // "TOUPTEK": <prefix>_SN_<serial>, else <prefix>_<device number>
};

/**
 * @brief Create a ToupTek-family camera driver under the given brand.
 *
 * create_touptek_camera() is this with ToupTek branding; OEM factories
 * (create_altair_camera) call it with their own SDK and branding.
 */
std::unique_ptr<CameraDriver> create_toupcam_family_camera(int device_number, int camera_index, ToupTekSDK& sdk,
                                                           ToupCameraBranding branding,
                                                           util::TaskClock& clock = util::default_task_clock());

/// Test seam (issue #1995): `hook` runs on the disconnecting thread of a
/// ToupTek-family camera (set_connected(false) and the destructor) after the
/// disconnect has stopped the stream and marked the camera closing, and before
/// it closes the capture session, with no driver lock held, so a case can drive
/// a StartExposure into that window. On the destructor path it runs twice: once
/// in the destructor, then again in the set_connected(false) the destructor makes
/// while still connected. Pass an empty function to clear it; a driver that is
/// not a ToupTek-family camera ignores it.
void set_disconnect_gap_hook_for_testing(CameraDriver& driver, std::function<void()> hook);

/// Test seam (issue #3371): `hook` runs on the exposure body's thread after it published its frame and before it
/// returns, with no driver lock held, so a case can act while ImageReady is true and the body still runs. Set before
/// the StartExposure; a driver that is not a ToupTek-family camera ignores it.
void set_frame_published_hook_for_testing(CameraDriver& driver, std::function<void()> hook);

/// Test seam (issue #3254): reads and clears the loss stamp (decision 0009 rule 3) of a ToupTek-family camera;
/// throws std::bad_cast for any other driver.
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(CameraDriver& driver);

/// Test seam: replaces how the PulseGuide timer's thread is spawned, so a case can
/// refuse it (throw std::system_error, as the OS does on EAGAIN). Set before the
/// first PulseGuide; a driver that is not a ToupTek-family camera ignores it.
void set_pulse_spawn_for_testing(CameraDriver& driver, std::function<std::thread(std::function<void()>)> spawn);

} // namespace alpacacore::vendor::touptek
