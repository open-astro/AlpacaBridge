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

#include "suite_rig_check.h"

#include <alpacacore/camera_driver.h>
#include <alpacacore/telescope_driver.h>
#include <alpacacore/util/error_handling.h>

#include <exception>

namespace alpacahttp {

namespace {

using alpacacore::CameraDriver;
using alpacacore::CameraState;
using alpacacore::TelescopeDriver;

bool pulse_guides(const TelescopeDriver& mount) {
    try {
        return mount.get_is_pulse_guiding();
    } catch (const alpacacore::AlpacaException& e) {
        // A mount without pulse guiding says so.
        return e.error_code() != alpacacore::AlpacaError::PropertyNotImplemented;
    }
}

}  // namespace

std::optional<util::SuiteBlock> suite_rig_check(const std::vector<std::shared_ptr<alpacacore::AlpacaDriver>>& devices) {
    bool tracking = false;
    for (const auto& device : devices) {
        const auto* camera = dynamic_cast<const CameraDriver*>(device.get());
        const auto* mount = dynamic_cast<const TelescopeDriver*>(device.get());
        if ((camera == nullptr && mount == nullptr) || device->get_connecting() || !device->get_connected()) continue;
        bool busy = true;
        try {
            if (camera != nullptr) {
                const CameraState state = camera->get_camera_state();
                busy = state != CameraState::Idle && state != CameraState::Error;
            } else {
                busy = mount->get_slewing() || pulse_guides(*mount);
                tracking = tracking || mount->get_tracking();
            }
        } catch (const std::exception&) {
            busy = true;  // it cannot say what it does
        }
        if (busy) return util::SuiteBlock{"busy", device->get_name() + " is working. Try again when it has finished."};
    }
    if (!tracking) return std::nullopt;
    return util::SuiteBlock{"tracking", "The mount is tracking. Stop tracking, then try again."};
}

}  // namespace alpacahttp
