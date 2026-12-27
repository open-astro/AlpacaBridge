// AlpacaHTTP
// Copyright (c) 2025-2026 Joey Troy and contributors
//
// This file is part of AlpacaHTTP.
//
// AlpacaHTTP is licensed under the GNU Affero General Public License,
// version 3 or (at your option) any later version (AGPL-3.0-or-later),
// with an additional permission allowing combination with proprietary
// device-vendor SDKs. See the LICENSE file in this repository for the full
// license text and the vendor-SDK linking exception, or the license online at:
// https://www.gnu.org/licenses/agpl-3.0.html

#include "rig_busy.h"

#include <alpacacore/camera_driver.h>
#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>

#include <exception>

namespace alpacahttp {

namespace {

using alpacacore::AlpacaDriver;
using alpacacore::CameraDriver;
using alpacacore::CameraState;
using alpacacore::TelescopeDriver;
using Activity = RigBusy::Activity;

// Connected is never asked while a connect or a disconnect runs (issue #130); such a device is not connected.
bool is_connected(const AlpacaDriver& device) { return !device.get_connecting() && device.get_connected(); }

std::optional<Activity> camera_activity(const CameraDriver& camera) {
    try {
        const CameraState state = camera.get_camera_state();
        // Error is an answer too: the camera failed and takes no exposure.
        if (state == CameraState::Idle || state == CameraState::Error) return std::nullopt;
        return Activity::Exposing;
    } catch (const std::exception&) {
        return Activity::Unknown;
    }
}

std::optional<Activity> mount_activity(const TelescopeDriver& mount) {
    bool unknown = false;
    const auto does = [&](bool (TelescopeDriver::*getter)() const) {
        try {
            return (mount.*getter)();
        } catch (const alpacacore::AlpacaException& e) {
            // A mount that cannot do it says so: IsPulseGuiding without a guide port.
            if (e.error_code() != alpacacore::AlpacaError::PropertyNotImplemented) unknown = true;
        } catch (const std::exception&) {
            unknown = true;
        }
        return false;
    };
    // Each one is asked although another failed: Slewing raises a failed GOTO while the mount goes on tracking.
    if (does(&TelescopeDriver::get_slewing)) return Activity::Slewing;
    if (does(&TelescopeDriver::get_is_pulse_guiding)) return Activity::PulseGuiding;
    if (does(&TelescopeDriver::get_tracking)) return Activity::Tracking;
    if (unknown) return Activity::Unknown;
    return std::nullopt;
}

std::optional<Activity> activity_of(const AlpacaDriver& device) {
    const auto* camera = dynamic_cast<const CameraDriver*>(&device);
    const auto* mount = dynamic_cast<const TelescopeDriver*>(&device);
    if ((camera == nullptr && mount == nullptr) || !is_connected(device)) return std::nullopt;
    const auto activity = camera != nullptr ? camera_activity(*camera) : mount_activity(*mount);
    // A device that disconnected meanwhile refused the question; it is not busy.
    if (activity == Activity::Unknown && !is_connected(device)) return std::nullopt;
    return activity;
}

}  // namespace

std::string RigBusy::text() const {
    switch (activity) {
        case Activity::Exposing:
            return device + " is taking an exposure. Try again when it has finished.";
        case Activity::Slewing:
            return device + " is slewing. Try again when it has stopped.";
        case Activity::PulseGuiding:
            return device + " is guiding. Stop guiding, then try again.";
        case Activity::Tracking:
            return device + " is tracking. Stop tracking or disconnect it, then try again.";
        case Activity::Unknown:
            break;
    }
    return device + " is connected, but its state cannot be read. Disconnect it, then try again.";
}

std::optional<RigBusy> rig_busy(const std::vector<std::shared_ptr<AlpacaDriver>>& devices) {
    const AlpacaDriver* named = nullptr;
    auto does = Activity::Unknown;
    for (const auto& device : devices) {
        const auto activity = activity_of(*device);
        if (!activity || (named != nullptr && *activity >= does)) continue;
        named = device.get();
        does = *activity;
    }
    if (named == nullptr) return std::nullopt;
    return RigBusy{does, named->get_name()};
}

}  // namespace alpacahttp
