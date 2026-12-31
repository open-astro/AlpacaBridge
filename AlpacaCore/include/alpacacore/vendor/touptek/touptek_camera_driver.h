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

#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

namespace alpacacore::vendor::touptek {

class ToupTekSDK;  // fault-injection seam (touptek_sdk_wrapper.h, issue #104)

/**
 * Which camera device holds which serial number, shared by the camera devices of one brand (issue #4124), so an entry
 * bound by index never opens the camera another entry is bound to.
 */
class ToupCameraClaims {
public:
    // Only a configuration edit may reserve the serial while the driver it replaces still holds it.
    // A connect always requires exclusive ownership.
    bool claim(const AlpacaDriver* owner, const std::string& serial, std::optional<int> replaces = std::nullopt);
    std::optional<int> owner_number(const std::string& serial);
    void release(const AlpacaDriver* owner);

private:
    std::mutex mutex_;
    struct Claim {
        int device_number;
        std::string serial;
    };
    std::map<const AlpacaDriver*, Claim> serials_;
};

/// The camera a config entry means.
struct ToupCameraBinding {
    int camera_index{0};                       // SDK enumeration position (0-based); used while no serial is known
    std::string serial;                        // the one camera to open, wherever it is listed; empty until learned
    std::string camera_name;                   // the model name learned with the serial; may be empty
    std::shared_ptr<ToupCameraClaims> claims;  // may be null
    /// Called after a connect that learned the camera, with no driver state lock held, to store what it learned.
    std::function<void(const std::string& serial, const std::string& camera_name)> on_identity_learned;
};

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

/// The same for a config entry's binding: by serial number once one is known.
std::unique_ptr<CameraDriver> create_touptek_camera(int device_number, ToupCameraBinding binding, ToupTekSDK& sdk,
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
std::unique_ptr<CameraDriver> create_toupcam_family_camera(int device_number, ToupCameraBinding binding,
                                                           ToupTekSDK& sdk, ToupCameraBranding branding,
                                                           util::TaskClock& clock = util::default_task_clock());

/// Test seams of a ToupTek-family camera, Altair included (issue #3888): each field is one hook point or one slot's
/// thread factory. Empty in production.
struct ToupTekCameraSeams {
    /// On the disconnecting thread (set_connected(false) and the destructor), after the disconnect has stopped the
    /// stream and marked the camera closing and before it closes the capture session, so a case can drive a
    /// StartExposure into that window (#1995). set_connected(false) holds transition_mutex_ there and no other driver
    /// lock; the destructor holds none and drops what the hook throws. On the destructor path it runs twice: once in
    /// the destructor, then again in the set_connected(false) the destructor makes while still connected.
    util::TestHook<void()> disconnect_gap;
    /// On the exposure body's thread after it published its frame and before it returns, with no driver lock held, so
    /// a case can act while ImageReady is true and the body still runs (#3371).
    util::TestHook<void()> frame_published;
    /// On the thread that reads IsPulseGuiding, after the camera answered and before the member returns, with no
    /// driver lock held, so a case can start the next pulse there (#3922).
    util::TestHook<void()> guiding_read;
    /// The PulseGuide timer slot, so a case can refuse its thread (throw std::system_error, as the OS does on EAGAIN).
    /// Set it before the first PulseGuide.
    util::TestSpawn pulse_spawn;
};

/// The seams of a camera from the factories above, valid for its lifetime. Throws std::bad_cast on any other driver.
ToupTekCameraSeams& seams_for_testing(CameraDriver& driver);

/// Test seam (issue #3254): reads and clears the loss stamp (decision 0009 rule 3) of a ToupTek-family camera;
/// throws std::bad_cast for any other driver.
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(CameraDriver& driver);

} // namespace alpacacore::vendor::touptek
