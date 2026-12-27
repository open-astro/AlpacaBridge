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

// Finds and opens the attached camera that carries a serial number (issue #4124), for the ToupTek-family camera and
// the thermal switch.

#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/touptek/touptek_sdk_wrapper.h>

#include <cstddef>
#include <string>
#include <vector>

namespace alpacacore::vendor::touptek {

struct OpenedToupCamera {
    std::size_t slot{};  // position in the listing it was found in
    HToupcam handle{};
    std::string serial;  // empty when the camera reports none
};

struct WantedToupCamera {
    std::string serial;
    std::string name;    // the stored model name; may be empty
    int index_hint{-1};  // the stored cameraIndex; -1 = none
};

/// "ATR2600M (index 1)".
inline std::string describe_toup_camera(const std::vector<ToupCameraInfo>& cameras, std::size_t slot) {
    return cameras[slot].name + " (index " + std::to_string(slot) + ")";
}

/// When the search opens camera @p slot: 0 first, 2 last. Only an open camera answers its serial, and an open starts
/// the cooler of a cooled one, so the likely camera goes first: the stored index, then the stored model, then the rest.
inline int toup_search_rank(const std::vector<ToupCameraInfo>& cameras, std::size_t slot,
                            const WantedToupCamera& wanted) {
    if (static_cast<int>(slot) == wanted.index_hint) return 0;
    return !wanted.name.empty() && cameras[slot].name == wanted.name ? 1 : 2;
}

/// Opens the camera of @p cameras that carries wanted.serial and returns it; every other camera it had to open is
/// closed again. Opens are shared (ToupTekSDK::open_camera_by_id), so a camera another device holds stays open.
/// Throws NotConnected naming the camera when none carries it; never binds another one.
inline OpenedToupCamera open_toup_camera_by_serial(ToupTekSDK& sdk, const std::vector<ToupCameraInfo>& cameras,
                                                   const WantedToupCamera& wanted, const std::string& label) {
    std::string others;
    std::string unread;
    const auto add = [](std::string& list, const std::string& text) { list += (list.empty() ? "" : ", ") + text; };
    for (int rank = 0; rank < 3; ++rank) {
        for (std::size_t slot = 0; slot < cameras.size(); ++slot) {
            if (toup_search_rank(cameras, slot, wanted) != rank) continue;
            HToupcam handle = nullptr;
            std::string serial;
            try {
                handle = sdk.open_camera_by_id(cameras[slot].id);
                serial = sdk.get_serial_number(handle);
            } catch (const std::exception& e) {
                // One camera another program holds must not hide the wanted one.
                add(unread, describe_toup_camera(cameras, slot) + ": " + e.what());
            }
            if (handle != nullptr && serial == wanted.serial) return {slot, handle, serial};
            if (handle != nullptr) {
                if (!serial.empty()) add(others, describe_toup_camera(cameras, slot));
                sdk.close_camera(handle);
            }
        }
    }
    throw AlpacaException(label + " camera " + (wanted.name.empty() ? "" : wanted.name + " ") + "with serial number " +
                              wanted.serial + " is not attached." +
                              (others.empty() ? "" : " Attached: " + others + ".") +
                              (unread.empty() ? "" : " Could not read: " + unread + ".") +
                              " To use another camera, clear the serial number in this device's settings.",
                          AlpacaError::NotConnected);
}

}  // namespace alpacacore::vendor::touptek
