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

#include <alpacacore/util/error_handling.h>

#include <functional>
#include <mutex>
#include <thread>
#include <utility>

namespace alpacacore::util {

/**
 * Test-seam fields (issue #3887). A driver keeps its callback hooks and spawn seams as named fields of one plain
 * struct in its public header, holds one member of that struct, and gives it out through one access function that
 * takes the base interface and throws on a driver of another type. Poll control, state queries and test actions are
 * not fields: they keep their free functions.
 */

template <typename Signature>
class TestHook;

/**
 * A callback a test installs at a named point of a driver; empty in production.
 *
 * The mutex is a leaf: it is held only to swap or copy the function, never while the hook runs, so a hook may set()
 * its own field, and set() may be called from any thread at any time. A call already running keeps the hook it copied.
 * Which driver locks are held at the point is the owning field's comment.
 */
template <typename R, typename... Args>
class TestHook<R(Args...)> {
public:
    TestHook() = default;
    TestHook(const TestHook&) = delete;
    TestHook& operator=(const TestHook&) = delete;

    /// Installs `hook`; an empty function clears it.
    void set(std::function<R(Args...)> hook) {
        std::lock_guard<std::mutex> lock(mutex_);
        hook_.swap(hook);  // the old hook dies with the parameter, after the lock is released
    }

    /// Runs the installed hook, or returns R() when there is none (false for bool). What the hook throws gets out.
    R operator()(Args... args) const {
        std::function<R(Args...)> hook;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            hook = hook_;
        }
        if (!hook) {
            return R();
        }
        return hook(std::forward<Args>(args)...);
    }

    /// The same for a hook point in a destructor: drops the result and anything the hook throws.
    void run_noexcept(Args... args) const noexcept {
        try {
            (void)(*this)(std::forward<Args>(args)...);
        } catch (...) {  // NOLINT(bugprone-empty-catch): a test seam must not end the process
        }
    }

private:
    mutable std::mutex mutex_;
    std::function<R(Args...)> hook_;
};

/**
 * Replaces the thread factory of one of a driver's background slots, so a test can refuse, hold or find its thread.
 * The driver binds it once in its constructor. It has no lock and keeps the slot's rule: set it before the slot's
 * first start(), or while no start is in flight.
 */
class TestSpawn {
public:
    using Spawn = std::function<std::thread(std::function<void()>)>;

    TestSpawn() = default;
    TestSpawn(const TestSpawn&) = delete;
    TestSpawn& operator=(const TestSpawn&) = delete;

    /// Forwards to `slot.set_spawn_for_testing()`. `slot` must outlive this field's last set().
    template <typename Slot>
    void bind(Slot& slot) {
        sink_ = [&slot](Spawn spawn) { slot.set_spawn_for_testing(std::move(spawn)); };
    }

    /// For an owner with another setter (AsyncConnectable's is protected).
    void bind_sink(std::function<void(Spawn)> sink) { sink_ = std::move(sink); }

    /// Throws when the driver never bound the field: the test would otherwise run on real threads unnoticed.
    void set(Spawn spawn) const {
        if (!sink_) {
            throw AlpacaException("Test spawn seam is not bound to a slot", AlpacaError::DriverException);
        }
        sink_(std::move(spawn));
    }

private:
    std::function<void(Spawn)> sink_;
};

}  // namespace alpacacore::util
