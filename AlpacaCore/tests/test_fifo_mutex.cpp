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

// util::FifoMutex (issue #3922): the order remotealpaca commands reach the upstream in.

#include <alpacacore/util/fifo_mutex.h>

#include <mutex>
#include <thread>
#include <vector>

#include "catch2_compat.h"

using alpacacore::util::FifoMutex;

TEST_CASE("FifoMutex - waiting threads get it in the order they asked", "[fifo_mutex][unit]") {
    FifoMutex mutex;
    std::vector<int> order;  // under mutex
    std::vector<std::thread> threads;
    std::vector<int> asked;
    mutex.lock();
    for (int i = 0; i < 8; ++i) {
        asked.push_back(i);
        threads.emplace_back([&mutex, &order, i] {
            const std::lock_guard<FifoMutex> lock(mutex);
            order.push_back(i);
        });
        while (mutex.waiting_for_testing() != static_cast<std::size_t>(i) + 1) std::this_thread::yield();
    }
    mutex.unlock();
    for (auto& thread : threads) thread.join();
    CHECK(order == asked);
    CHECK(mutex.waiting_for_testing() == 0);
}

TEST_CASE("FifoMutex - try_lock takes a free mutex and never overtakes a waiting thread", "[fifo_mutex][unit]") {
    FifoMutex mutex;
    REQUIRE(mutex.try_lock());
    CHECK_FALSE(mutex.try_lock());
    std::thread waiter([&mutex] { const std::lock_guard<FifoMutex> lock(mutex); });
    while (mutex.waiting_for_testing() != 1) std::this_thread::yield();
    CHECK_FALSE(mutex.try_lock());
    mutex.unlock();
    waiter.join();
    CHECK(mutex.try_lock());
    mutex.unlock();
}
