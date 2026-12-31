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

#include <alpacacore/vendor/svbony/svbony_camera_driver.h>

#include <algorithm>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace alpacacore::vendor::svbony {

// One table per catalog. A configured or learned serial stays reserved through a disconnect. A provisional
// reservation lives only until the handshake fails or publishes the new binding.
struct CameraClaim {
    int number;
    std::string serial;
    std::weak_ptr<const CameraClaim> predecessor;
};

class CameraClaims {
public:
    std::shared_ptr<const CameraClaim> reserve(int number, const std::string& serial,
                                               std::optional<int> replaces = std::nullopt) {
        std::lock_guard lock(mutex_);
        std::erase_if(owners_, [](const auto& owner) { return owner.expired(); });
        auto ticket = std::make_shared<CameraClaim>(number, serial, std::weak_ptr<const CameraClaim>{});
        for (const auto& owner : owners_) {
            auto active = owner.lock();
            if (!active || active->serial != serial) continue;
            if (active->number != replaces || !active->predecessor.expired()) return {};
            ticket->predecessor = active;
        }
        owners_.push_back(ticket);
        return ticket;
    }

private:
    std::mutex mutex_;
    std::vector<std::weak_ptr<const CameraClaim>> owners_;
};

struct CameraBinding {
    std::string name;
    std::shared_ptr<CameraClaims> claims;
    std::string serial;
    std::shared_ptr<const CameraClaim> reservation;
    std::function<void(const std::string&, const std::string&)> store;
};

std::unique_ptr<CameraDriver> create_bound_camera(int number, int index, SVBSDK& sdk, CameraBinding binding);

}  // namespace alpacacore::vendor::svbony
