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
#include <alpacacore/vendor/zwo/zwo_camera_identity.h>
#include <alpacacore/vendor/zwo/zwo_sdk_wrapper.h>

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace alpacacore::vendor::zwo {

/**
 * @brief Create a ZWO camera driver by camera ID.
 *
 * @param device_number Alpaca device number
 * @param camera_id ZWO SDK camera ID
 * @return Unique pointer to camera driver
 */
std::unique_ptr<CameraDriver> create_zwo_camera(int device_number, int camera_id);

// Test seam: sdk and clock are non-owning and must outlive the returned driver
// and any in-flight ZWO SDK operation started by it.
std::unique_ptr<CameraDriver> create_zwo_camera(int device_number, int camera_id, ZWOSDK& sdk,
                                                util::TaskClock& clock = util::default_task_clock());

/// Test seams of the ZWO camera (issue #3888). Empty in production.
struct ZwoCameraSeams {
    /// After a link loss was latched and the pulse-guide timer cancelled, on the thread whose device call found it. A
    /// blocking hook is safe only on the exposure-status loss path, which holds no driver lock; other loss callers may
    /// hold mutex_. Release and join such a caller before the driver is destroyed.
    util::TestHook<void()> after_loss_cancel;
    /// Each Connect passes it the loss stamp it consumes (decision 0009 rule 3), the task-clock time the link was lost
    /// or nullopt, before it opens the camera, with transition_mutex_ held and mutex_ released. It must not block.
    util::TestHook<void(std::optional<util::TaskClock::clock::time_point>)> on_relink;

    /// The pulse-guide timer slot, to refuse an ST4 timer start after the SDK activated a guide line. Set it before the
    /// first PulseGuide.
    util::TestSpawn pulse_spawn;
    /// The exposure body's slot (#3371). Set it while no exposure is running.
    util::TestSpawn exposure_spawn;
};

/// The seams of a camera from any factory in this header, valid for its lifetime. Throws std::bad_cast on any other
/// driver.
ZwoCameraSeams& seams_for_testing(CameraDriver& driver);

/**
 * @brief Create a ZWO camera driver by camera index (enumeration order).
 *
 * @param device_number Alpaca device number
 * @param camera_index ZWO SDK camera index (0-based)
 * @return Unique pointer to camera driver
 */
std::unique_ptr<CameraDriver> create_zwo_camera_by_index(int device_number, int camera_index);

/**
 * @brief What a ZWO camera config entry binds a driver to.
 *
 * \p identity is resolved against a fresh enumeration on every connect
 * (serial first, then model name, then the id/index hints), so a camera
 * re-plugged under another index still binds by serial. \p unique_id is the
 * stored UniqueID a serial-less body reports; \p claimed_serials are the
 * serials other config entries bind, which a serial-less entry skips.
 */
/// Serials learned at connect, per device number: an entry bound earlier cannot see them in its peers (#2074).
class ZwoConnectClaims {
public:
    void claim(int device_number, const std::string& serial) {
        std::lock_guard<std::mutex> lock(mutex_);
        serials_[device_number] = serial;
    }
    /// Forgets every entry not in @p device_numbers: a removed or rebinding entry no longer claims its camera.
    void retain(const std::set<int>& device_numbers) {
        std::lock_guard<std::mutex> lock(mutex_);
        std::erase_if(serials_, [&](const auto& entry) { return device_numbers.count(entry.first) == 0; });
    }
    std::set<std::string> others(int device_number) const {
        std::lock_guard<std::mutex> lock(mutex_);
        std::set<std::string> claimed;
        for (const auto& [number, serial] : serials_) {
            if (number != device_number) claimed.insert(serial);
        }
        return claimed;
    }

private:
    mutable std::mutex mutex_;
    std::map<int, std::string> serials_;
};

struct ZwoCameraBinding {
    ZwoConfiguredIdentity identity;
    std::string unique_id;
    std::set<std::string> claimed_serials;
    std::shared_ptr<ZwoConnectClaims> connect_claims;
    /// Called after a connect with what the entry did not store; an empty argument was not learned.
    std::function<void(const std::string& serial, const std::string& model_name)> on_identity_learned;
    // Setup policy, not identity: absent uses 40 clamped to the camera's capabilities.
    std::optional<std::int64_t> usb_bandwidth;
};

/// List every camera. Only the named model is opened to read its serial, or every model when the filter is empty.
std::vector<ZwoEnumeratedCamera> enumerate_zwo_cameras(const std::string& only_model_name = {});

/// Create a camera driver for a config entry. See ZwoCameraBinding.
std::unique_ptr<CameraDriver> create_zwo_camera_bound(int device_number, const ZwoCameraBinding& binding);
std::unique_ptr<CameraDriver> create_zwo_camera_bound(int device_number, const ZwoCameraBinding& binding, ZWOSDK& sdk,
                                                      util::TaskClock& clock = util::default_task_clock());
std::unique_ptr<CameraDriver> create_zwo_camera_by_index(int device_number, int camera_index, ZWOSDK& sdk,
                                                         util::TaskClock& clock = util::default_task_clock());

}  // namespace alpacacore::vendor::zwo
