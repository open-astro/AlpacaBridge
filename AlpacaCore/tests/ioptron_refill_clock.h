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

#include "driver_rig.h"

namespace alpacacore::test {

// Lets a test hold the first clock read of an in-flight status cache refill.
struct RefillClock final : util::TaskClock {
    FakeTaskClock inner;
    mutable Latch refill;
    mutable std::atomic<bool> hold{false};
    clock::time_point now() const override {
        if (hold.exchange(false)) refill.block();
        return inner.now();
    }
    bool wait_for(std::unique_lock<std::mutex>& lock, std::condition_variable& cv, std::chrono::nanoseconds time,
                  const std::function<bool()>& pred) override {
        return inner.wait_for(lock, cv, time, pred);
    }
    void sleep_for(std::chrono::nanoseconds time) override { inner.sleep_for(time); }
};

}  // namespace alpacacore::test
