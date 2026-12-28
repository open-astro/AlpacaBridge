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

#include <alpacacore/util/test_seams.h>

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

namespace alpacacore::util {

/// Test seams of a SharedLinkRegistry. Empty in production. Neither runs with the registry mutex held.
struct SharedLinkSeams {
    /// On the last holder's thread, once the link can no longer be joined and before its port closes.
    TestHook<void()> closing;
    /// On an acquire() thread that has to wait for another acquire() or for a closing link, before it waits.
    TestHook<void()> waiting;
};

/**
 * @brief One live link per key (a port path), shared by every device behind that port.
 *
 * The drivers own the link; the registry holds a weak pointer. The link closes its port in its destructor, on the
 * thread of the last holder that lets go, and until that has ended the key is not free: acquire() waits for it, so a
 * Connect never meets its own service's claim on the port. One acquire() at a time opens a key; another key is never
 * held up.
 *
 * `Link` needs `link_alive() noexcept`. The registry mutex is a leaf held for map access only: links are opened,
 * asked and destroyed outside it. Must outlive every link: give it static storage and never destroy it.
 */
template <typename Link>
class SharedLinkRegistry {
public:
    SharedLinkRegistry() = default;
    SharedLinkRegistry(const SharedLinkRegistry&) = delete;
    SharedLinkRegistry& operator=(const SharedLinkRegistry&) = delete;

    /// The live link on @p key, or a new one from @p open. A lost link is replaced; its holders keep their pointer.
    /// What @p open throws gets out, and the key is free again. Waits, without a limit of its own, for an open or a
    /// close under way on the same key.
    std::shared_ptr<Link> acquire(const std::string& key, const std::function<std::unique_ptr<Link>()>& open) {
        const OpenerRole role(*this, key);
        {
            const std::shared_ptr<Link> existing = find(key);
            if (existing && existing->link_alive()) return existing;
        }
        std::unique_ptr<Link> opened = open();
        // Built before the lock: should it throw, the deleter takes the lock itself.
        const std::uint64_t id = last_id_.fetch_add(1) + 1;
        std::shared_ptr<Link> link(opened.release(), Closer{this, key, id});
        std::lock_guard<std::mutex> lock(mutex_);
        Slot& slot = slots_[key];
        slot.link = link;
        slot.open_id = id;
        return link;
    }

    /// Forgets every link; each holder keeps its own pointer.
    void clear_for_testing() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            slots_.clear();
        }
        changed_.notify_all();
    }

    SharedLinkSeams& seams_for_testing() { return seams_; }

private:
    struct Slot {
        std::weak_ptr<Link> link;
        // The number of the link `link` names, until its destructor has ended; 0 for none. Set with an expired `link`,
        // the last holder is still closing it.
        std::uint64_t open_id = 0;
        bool opening = false;  // one acquire() is at work on this key
    };

    // The link's deleter: only once the destructor has ended is the key free. A lost link that another one has replaced
    // no longer has a say in the slot.
    struct Closer {
        SharedLinkRegistry* registry;
        std::string key;
        std::uint64_t id = 0;
        void operator()(Link* link) const {
            registry->seams_.closing.run_noexcept();
            delete link;  // NOLINT(cppcoreguidelines-owning-memory): the shared_ptr's deleter
            registry->update(key, [this](Slot& slot) {
                if (slot.open_id == id) slot.open_id = 0;
            });
        }
    };

    // The one acquire() at work on a key.
    class OpenerRole {
    public:
        OpenerRole(SharedLinkRegistry& registry, const std::string& key) : registry_(registry), key_(key) {
            std::unique_lock<std::mutex> lock(registry_.mutex_);
            if (!registry_.free_locked(key_)) {
                lock.unlock();
                registry_.seams_.waiting();
                lock.lock();
                registry_.changed_.wait(lock, [this] { return registry_.free_locked(key_); });
            }
            registry_.slots_[key_].opening = true;
        }
        ~OpenerRole() {
            registry_.update(key_, [](Slot& slot) { slot.opening = false; });
        }
        OpenerRole(const OpenerRole&) = delete;
        OpenerRole& operator=(const OpenerRole&) = delete;

    private:
        SharedLinkRegistry& registry_;
        const std::string key_;
    };

    // Caller holds mutex_. No open under way, and no link that has lost its last holder but not closed yet.
    bool free_locked(const std::string& key) const {
        const auto it = slots_.find(key);
        if (it == slots_.end()) return true;
        return !it->second.opening && (it->second.open_id == 0 || !it->second.link.expired());
    }

    std::shared_ptr<Link> find(const std::string& key) {
        std::lock_guard<std::mutex> lock(mutex_);
        return slots_[key].link.lock();
    }

    // Changes a slot that still exists, drops it once idle, and wakes the waiters.
    template <typename Change>
    void update(const std::string& key, Change change) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            const auto it = slots_.find(key);
            if (it != slots_.end()) {
                change(it->second);
                if (!it->second.opening && it->second.open_id == 0) slots_.erase(it);
            }
        }
        changed_.notify_all();
    }

    std::mutex mutex_;
    std::condition_variable changed_;
    std::map<std::string, Slot> slots_;
    std::atomic<std::uint64_t> last_id_{0};
    SharedLinkSeams seams_;
};

}  // namespace alpacacore::util
