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

#include <algorithm>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace alpacacore::util {

// One table per SDK in a catalog. A configured or learned serial stays reserved through a disconnect. A provisional
// reservation lives only until the handshake fails or publishes the new binding.
// A replacement may reserve the same serial but cannot use it until its predecessor releases it.
struct CameraClaim {
    int number;
    std::string serial;
    std::vector<std::weak_ptr<const CameraClaim>> predecessors{};

    bool blocked() const {
        return std::any_of(predecessors.begin(), predecessors.end(), [](const auto& p) { return !p.expired(); });
    }
};

class CameraClaims {
public:
    // A duplicate from disk stays registered and holds its place if earlier owners are removed.
    enum class Mode : std::uint8_t { Exclusive, FromDisk };

    std::shared_ptr<const CameraClaim> reserve(int number, const std::string& serial,
                                               std::optional<int> replaces = std::nullopt,
                                               Mode mode = Mode::Exclusive) {
        std::lock_guard lock(mutex_);
        std::erase_if(owners_, [](const auto& owner) { return owner.expired(); });
        auto ticket = std::make_shared<CameraClaim>(number, serial);
        for (const auto& owner : owners_) {
            auto active = owner.lock();
            if (!active || active->serial != serial) continue;
            if (mode == Mode::Exclusive && (active->number != replaces || active->blocked())) return {};
            ticket->predecessors.push_back(active);
        }
        owners_.push_back(ticket);
        return ticket;
    }

private:
    std::mutex mutex_;
    std::vector<std::weak_ptr<const CameraClaim>> owners_;
};

}  // namespace alpacacore::util
