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

#include <condition_variable>
#include <cstdint>
#include <mutex>

namespace alpacacore::util {

// A mutex that threads get in the order they called lock(). std::mutex promises no order, so a later caller can
// overtake one that already waits. Meets Lockable, for std::unique_lock and std::lock_guard. Its own mutex and
// condition variable are leaves: nothing else is taken under them.
class FifoMutex {
public:
    FifoMutex() = default;
    FifoMutex(const FifoMutex&) = delete;
    FifoMutex& operator=(const FifoMutex&) = delete;

    void lock() {
        std::unique_lock<std::mutex> lock(mutex_);
        const std::uint64_t ticket = next_++;
        turn_cv_.wait(lock, [this, ticket] { return serving_ == ticket; });
    }

    // False while a thread holds it or waits for it: it never overtakes a waiting thread.
    bool try_lock() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (serving_ != next_) return false;
        ++next_;
        return true;
    }

    void unlock() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ++serving_;
        }
        turn_cv_.notify_all();
    }

    // How many threads wait in lock(), for a test that needs them queued in a known order.
    std::uint64_t waiting_for_testing() const {
        std::lock_guard<std::mutex> lock(mutex_);
        const std::uint64_t taken = next_ - serving_;  // the holder and the waiting threads
        return taken == 0 ? 0 : taken - 1;
    }

private:
    mutable std::mutex mutex_;
    std::condition_variable turn_cv_;
    std::uint64_t next_ = 0;     // the ticket the next lock() takes
    std::uint64_t serving_ = 0;  // the ticket that holds the mutex, or next_ when none does
};

}  // namespace alpacacore::util
