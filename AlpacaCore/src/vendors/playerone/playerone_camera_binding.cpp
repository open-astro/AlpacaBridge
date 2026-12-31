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

#include "playerone_camera_binding.h"

#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>

#include <algorithm>
#include <utility>

#include "camera_identity_text.h"

namespace alpacacore::vendor::playerone {

std::shared_ptr<const util::CameraClaim> CameraBinding::reserve(int number, const std::string& selected) const {
    if (!valid_identity_text(selected))
        throw AlpacaException("Invalid serial number from Player One camera", AlpacaError::NotConnected);
    if (!claims || selected.empty()) return {};
    auto held = claim ? claim : claims->reserve(number, selected);
    if (!held || held->blocked())
        throw AlpacaException("Player One camera " + selected + " is already in use", AlpacaError::NotConnected);
    return held;
}

void CameraBinding::remember(std::shared_ptr<const util::CameraClaim> held, const PlayerOneCameraInfo& camera) {
    claim = std::move(held);
    if (camera.serial_number.empty()) return;
    const auto model = camera_identity_name(camera.name);
    unsaved = unsaved || serial != camera.serial_number || name != model;
    serial = camera.serial_number;
    name = model;
    if (unsaved && store) {
        try {
            store(serial, name);
            unsaved = false;
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN("PlayerOne", "Could not store camera identity: " + std::string(e.what()));
        }
    }
}

PlayerOneCameraInfo CameraBinding::select(const std::vector<PlayerOneCameraInfo>& cameras) const {
    if (!valid_identity_text(serial))
        throw AlpacaException("Invalid saved Player One serial number", AlpacaError::NotConnected);
    auto selected = cameras.end();
    if (serial.empty()) {
        if (cameras.empty()) throw AlpacaException("No Player One cameras detected", AlpacaError::NotConnected);
        if (index < 0 || index >= static_cast<int>(cameras.size()))
            throw AlpacaException("Camera index out of range", AlpacaError::InvalidValue);
        selected = cameras.begin() + index;
        // The SDK skips failed property reads. Never learn the next camera from a shifted position.
        if (selected->index != index)
            throw AlpacaException("Incomplete Player One camera listing. Try again.", AlpacaError::NotConnected);
    } else {
        selected =
            std::find_if(cameras.begin(), cameras.end(), [&](const auto& c) { return c.serial_number == serial; });
        if (selected == cameras.end())
            throw AlpacaException("Player One camera " + name + " (serial " + serial + ") is not attached",
                                  AlpacaError::NotConnected);
    }
    if (ambiguous_camera_serial(cameras, selected->serial_number))
        throw AlpacaException("Multiple Player One cameras report the same serial number", AlpacaError::NotConnected);
    return *selected;
}

}  // namespace alpacacore::vendor::playerone
