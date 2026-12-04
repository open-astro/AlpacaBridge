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

#include <alpacacore/telescope_driver.h>

#include <barrier>
#include <future>

namespace alpacacore::test {

// Call on a connected fake before the lifecycle storm. Two clients exercise the
// setter and getter independently so TSan observes both accesses in [stress].
inline bool concurrent_slew_settle_time_reads_are_valid(TelescopeDriver& driver) {
    const int previous = driver.get_slew_settle_time();
    driver.set_slew_settle_time(0);
    std::barrier clients(2);
    auto writer = std::async(std::launch::async, [&] {
        clients.arrive_and_wait();
        for (int i = 0; i < 500; ++i) driver.set_slew_settle_time(i % 2);
    });
    clients.arrive_and_wait();
    bool valid = true;
    for (int i = 0; i < 500; ++i) {
        const int value = driver.get_slew_settle_time();
        if (value != 0 && value != 1) valid = false;
    }
    writer.get();
    driver.set_slew_settle_time(previous);
    return valid;
}

}  // namespace alpacacore::test
