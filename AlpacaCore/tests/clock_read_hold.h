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

#include <atomic>
#include <functional>
#include <thread>

#include "driver_rig.h"
#include "fake_task_clock.h"

namespace alpacacore::test {

// Holds one driver thread at a chosen clock read, so a case can act between two steps of its body that have no seam of
// their own. Declare it before the rig and a ReleaseLatchOnExit{hold.latch} after it.
struct ClockReadHold {
    Latch latch;

    // The `nth` now() from here on that `of` accepts blocks on the latch, once.
    void arm(FakeTaskClock& clock, int nth, std::function<bool(std::thread::id)> of) {
        reads_left_ = nth;
        clock.set_before_now([this, of = std::move(of)] {
            if (of(std::this_thread::get_id()) && reads_left_.load() > 0 && reads_left_.fetch_sub(1) == 1) {
                latch.block();
            }
        });
    }
    // Any thread but this one.
    void arm(FakeTaskClock& clock, int nth) {
        arm(clock, nth, [me = std::this_thread::get_id()](std::thread::id id) { return id != me; });
    }

private:
    std::atomic<int> reads_left_{0};
};

}  // namespace alpacacore::test
