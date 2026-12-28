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

#pragma once

// "Is the rig busy": whether a connected camera or mount does something that a restart of this server would spoil.
// Whoever is about to install software asks it last, right before the installer starts (docs/software-update.md).
//
// It only reads. The devices are asked through const getters, so it can stop nothing and move nothing, and it does
// not count as client activity for the motion watchdog (open-astro#547). The getters answer from the driver's own
// state and do not wait on the device (decision 0016).

#include <alpacacore/alpacadriver.h>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace alpacahttp {

struct RigBusy {
    // In the order of what is reported first when several devices are busy.
    enum class Activity : std::uint8_t {
        Exposing,  // a camera, from StartExposure until the image is read out
        Slewing,
        PulseGuiding,
        Tracking,
        Unknown,  // connected, but its state cannot be read
    };

    Activity activity;
    std::string device;  // its Name

    // For the operator: the device, what it does and what to do about it.
    std::string text() const;
};

// nullopt when no camera takes an exposure and no mount slews, pulse-guides or tracks. A connected camera or mount
// whose state cannot be read is busy; one that is not connected, or is still connecting, is not. Every other device
// type is ignored.
std::optional<RigBusy> rig_busy(const std::vector<std::shared_ptr<alpacacore::AlpacaDriver>>& devices);

}  // namespace alpacahttp
