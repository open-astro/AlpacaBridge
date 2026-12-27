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
#include <mutex>

namespace alpacacore::util {

/**
 * The one link a vendor's mounts share per bridge (#3906). Each driver owns its protocol wrapper, with its own port,
 * loss latch and lock, so no call of one configured entry can reach or close another entry's mount. This holds only
 * which wrapper has the link, for connect() to refuse a second one.
 *
 * connect() holds connect_mutex() from the holder() check to hold(), before the wrapper's own lock: a second Connect
 * waits for the first one's outcome. The wrapper calls release() once its port or socket is closed.
 */
template <typename Wrapper>
class SingleLink {
public:
    std::mutex& connect_mutex() { return connect_mutex_; }

    /// The wrapper that has the link, or null. Lock-free.
    Wrapper* holder() const noexcept { return holder_.load(); }

    void hold(Wrapper* wrapper) noexcept { holder_.store(wrapper); }

    /// Gives the link up if `wrapper` has it. Another wrapper's hold is left alone.
    void release(Wrapper* wrapper) noexcept { holder_.compare_exchange_strong(wrapper, nullptr); }

private:
    std::mutex connect_mutex_;
    std::atomic<Wrapper*> holder_{nullptr};
};

}  // namespace alpacacore::util
