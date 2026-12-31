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
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

namespace alpacacore::util {

/**
 * Which session holds the one link that every configured mount of a brand shares (#3906). An entry whose link was
 * lost releases the port, so another entry can connect; from then on the lost entry's calls must not reach, stop or
 * close that other mount. Each successful connect opens a session with a new number. Each driver owns a
 * SharedLinkHandle, which keeps the number of the session it opened, and every call through the handle names it.
 *
 * The protocol wrapper owns one SharedLink. It calls open(), lose() and caller_owns() under its exchange lock, so a
 * command that waited there while the link changed hands is judged when it gets the lock. The readers are lock-free,
 * except fault(), which takes a leaf mutex that no exchange holds.
 */
class SharedLink {
public:
    /// The session a handle opened, times two, plus one once the handle released it. 0: none.
    using Slot = std::atomic<std::uint64_t>;

    /// Names the calling handle for the calls this thread makes while it lives. A null slot, or no Caller, is a caller
    /// that acts on whatever session there is: the wrapper itself, the tests, and a Connect that takes the link.
    class Caller {
    public:
        explicit Caller(Slot* slot) noexcept : outer_(std::exchange(current_slot(), slot)) {}
        ~Caller() { current_slot() = outer_; }
        Caller(const Caller&) = delete;
        Caller& operator=(const Caller&) = delete;

    private:
        Slot* outer_;
    };

    /// A new session, not lost, held by the caller. The caller's slot comes last: until then it has no session, which
    /// alive() does not take for a lost one.
    void open() noexcept {
        const std::uint64_t word = (id() + 1) << 1;
        word_.store(word);
        if (Slot* slot = current_slot()) slot->store(word);
    }

    /// The link of the present session is gone.
    void lose(const std::string& reason) {
        {
            std::lock_guard<std::mutex> lock(fault_mutex_);
            fault_ = reason;
            fault_id_ = id();
        }
        word_.store(word_.load() | kLost);
    }

    /// The caller's Disconnect: it no longer minds who opens the next session.
    static void release() noexcept {
        if (Slot* slot = current_slot()) slot->store(slot->load() | kReleased);
    }
    /// The start of the caller's next Connect: it has no session, so none that is lost.
    static void forget() noexcept {
        if (Slot* slot = current_slot()) slot->store(0);
    }

    bool lost() const noexcept { return (word_.load() & kLost) != 0; }

    /// Whether the present session is the caller's: an exchange, a close or an interrupt of another caller is refused.
    bool caller_owns() const noexcept {
        const Slot* slot = current_slot();
        return slot == nullptr || (slot->load() >> 1) == id();
    }

    /// False once the caller's session is lost, or another one was opened over it. A caller with no session, or one
    /// that released it before another entry connected, has nothing to lose.
    bool alive() const noexcept {
        const Slot* slot = current_slot();
        if (slot == nullptr) return !lost();
        std::uint64_t mine = 0;
        std::uint64_t word = 0;
        do {  // the two of one moment: the caller may connect on another thread
            mine = slot->load();
            word = word_.load();
        } while (slot->load() != mine);
        if ((mine >> 1) == (word >> 1)) return (word & kLost) == 0;
        return mine == 0 || (mine & kReleased) != 0;
    }

    /// Why the caller's session was lost, or empty. With no Caller: the present session.
    std::string fault() const {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        return fault_is_callers() ? fault_ : std::string();
    }
    void clear_fault() {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        if (fault_is_callers()) fault_.clear();
    }

private:
    static constexpr std::uint64_t kLost = 1;
    static constexpr std::uint64_t kReleased = 1;

    static Slot*& current_slot() noexcept {
        static thread_local Slot* slot = nullptr;
        return slot;
    }

    std::uint64_t id() const noexcept { return word_.load() >> 1; }
    bool fault_is_callers() const noexcept {
        const Slot* slot = current_slot();
        return (slot == nullptr ? id() : slot->load() >> 1) == fault_id_;
    }

    std::atomic<std::uint64_t> word_{0};  // the session number times two, plus one once its link is lost
    mutable std::mutex fault_mutex_;
    std::string fault_;
    std::uint64_t fault_id_ = 0;
};

/**
 * A protocol wrapper's pointer to its implementation, which all wrappers of the vendor share. `handle->member()` names
 * this handle as the SharedLink::Caller until the end of that full expression. `any_session`: the process-wide
 * instance, which acts on whatever session there is.
 */
template <typename Impl>
class SharedLinkHandle {
public:
    explicit SharedLinkHandle(std::shared_ptr<Impl> impl, bool any_session = false)
        : impl_(std::move(impl)), any_session_(any_session) {}

    class Call {
    public:
        Call(Impl* impl, SharedLink::Slot* slot) noexcept : impl_(impl), caller_(slot) {}
        Impl* operator->() const noexcept { return impl_; }

    private:
        Impl* impl_;
        SharedLink::Caller caller_;
    };

    Call operator->() const noexcept { return Call(impl_.get(), any_session_ ? nullptr : &slot_); }

private:
    std::shared_ptr<Impl> impl_;
    bool any_session_;
    mutable SharedLink::Slot slot_{0};
};

}  // namespace alpacacore::util
