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
#include <alpacacore/util/link_epoch.h>

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace alpacacore::vendor::zwo {

/**
 * @brief Open bookkeeping for a ZWO SDK whose ids several drivers may hold (issue #1500).
 *
 * SDK-free: the wrapper passes the real open, close and serial read as Ops, a test fake passes
 * raw units. One mutex serialises every SDK entry point but the two exceptions below: per-device calls run in call(),
 * enumeration and info in unchecked().
 *
 * Each real open gets a link from a counter (never handed out twice) and records the serial
 * read at that open ("" for a unit that reports none). A later open of a held id reads the
 * serial again: the same serial shares the open; another serial, or a loss code, retires the
 * entry (the old handle is closed best effort at once, decision 0009 rule 3) and opens afresh;
 * any other read failure fails that open and keeps the entry. A per-device call runs only under
 * the caller's link for that id (with_link() on the calling thread): no link is a
 * DriverException, a retired link (or link 0) is NotConnected, both refused before the SDK is touched, and
 * a loss code from the call retires the entry.
 *
 * Ops::listed, when set, is the check for a pull the SDK does not report (issue #1667: ASI SDK 1.41 answered a bare
 * cable pull with ASI_ERROR_GENERAL_ERROR or with success, never a removal code). A per-device call whose body throws
 * a DriverException (a generic SDK code, or any DriverException the wrapper's body throws itself), or whose result the
 * caller's `failed` predicate rejects (an ASI_EXP_FAILED status), asks whether the SDK still enumerates the id; one
 * it no longer lists retires the entry and the call throws NotConnected. A check on a unit that is still listed
 * changes nothing.
 * A call that succeeds is never checked, so a pull that the SDK answers with success is found by the next failure.
 *
 * call_unserialised() is the one per-device call that must not hold the mutex (a blocking bulk
 * download): it checks the link in one hold, runs with no lock, and counts as in flight. A loss
 * retires the entry at once for every later caller, but the dead handle is closed only when the
 * last in-flight call returns, so a close never lands under a running transfer; a reopen of that
 * id meanwhile is refused (InvalidOperation) until the close happened.
 *
 * call_exclusive() is for a per-device call that blocks for seconds (ASIStopExposure, #3910). It runs with the mutex
 * released, so calls on other ids go on, and it is alone on its own id: every other per-device call on that id waits
 * for it to return. What touches the whole library (an open, a close, the enumeration) waits until no exclusive call
 * runs. The enumeration check after a failure does not wait: it is skipped, which is no evidence of a pull, and the
 * next failure asks again. An entry a loss retires meanwhile is closed when the last exclusive call returns.
 *
 * Residual: a held unit with no serial cannot be proven after a replug. open() shares it;
 * open_candidate() skips it.
 */
class SharedOpenTable {
public:
    struct Ops {
        std::function<void(int)> real_open;
        std::function<void(int)> real_close;
        std::function<std::string(int)> read_serial;
        /// True while the SDK still enumerates the id. Empty: no enumeration check (a removal code is the only loss).
        std::function<bool(int)> listed{};
    };
    struct Opened {
        std::uint64_t link{};
        std::string serial;
    };

    explicit SharedOpenTable(Ops ops) : ops_(std::move(ops)) {}

    /// Opens @p id, or shares a held open of the same unit; returns the link and the serial read.
    Opened open(int id) {
        const auto lock = lock_unchecked();
        return open_locked(id);
    }

    /// As open(), but never shares a held open whose unit reported no serial (nullopt then).
    std::optional<Opened> open_candidate(int id) {
        const auto lock = lock_unchecked();
        const auto it = entries_.find(id);
        if (it != entries_.end() && it->second.serial_at_open.empty()) {
            return std::nullopt;
        }
        return open_locked(id);
    }

    /// Drops one holder of @p link; the last one really closes (its error propagates). A retired or
    /// unknown link is a no-op.
    void close(int id, std::uint64_t link) {
        const auto lock = lock_unchecked();
        const auto it = entries_.find(id);
        if (it == entries_.end() || link == 0 || it->second.link != link) {
            return;
        }
        if (--it->second.open_count > 0) {
            return;
        }
        if (it->second.inflight > 0) {  // a transfer is running: the last one out closes
            retire(id);
            return;
        }
        entries_.erase(it);
        ops_.real_close(id);
    }

    /// A per-device SDK call, checked against the caller's link for @p id in the same hold.
    template <class Fn>
    decltype(auto) call(int id, Fn&& fn) {
        std::unique_lock<std::mutex> lock(mutex_);
        wait_turn(lock, id);
        return run_locked(id, std::forward<Fn>(fn));
    }

    /// As call(), for a body that reports a failure in its result, not by throwing: when @p failed holds for the
    /// result and the SDK no longer enumerates @p id, the entry is retired and the call throws NotConnected.
    template <class Fn, class Failed>
    auto call(int id, Fn&& fn, Failed&& failed) {
        std::unique_lock<std::mutex> lock(mutex_);
        wait_turn(lock, id);
        auto result = run_locked(id, std::forward<Fn>(fn));
        if (std::forward<Failed>(failed)(result) && unlisted_locked(id)) {
            retire(id);
            throw_unlisted(id, "the call failed");
        }
        return result;
    }

    /// As call(), but @p fn runs with no lock held, so a blocking transfer stalls no other SDK call. The caller's
    /// link is checked before @p fn starts; a loss code from @p fn retires the entry if it is still that link.
    template <class Fn>
    decltype(auto) call_unserialised(int id, Fn&& fn) {
        std::uint64_t link = 0;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            const auto it = wait_turn(lock, id);
            link = it->second.link;
            ++it->second.inflight;
        }
        const InFlightGuard guard(*this, id);
        try {
            return std::forward<Fn>(fn)();
        } catch (const std::exception& e) {
            const bool loss = util::is_link_loss(e);
            if (loss || is_generic_failure(e)) {
                std::lock_guard<std::mutex> lock(mutex_);
                const auto it = entries_.find(id);
                if (it != entries_.end() && it->second.link == link) {
                    if (loss) {
                        retire(id);
                    } else if (unlisted_locked(id)) {
                        retire(id);  // this call is still in flight, so its guard closes the handle
                        throw_unlisted(id, e.what());
                    }
                }
            }
            throw;
        }
    }

    /// As call(), but @p fn runs with the mutex released: calls on other ids go on, calls on this id wait for it.
    template <class Fn>
    void call_exclusive(int id, Fn&& fn) {
        {
            std::unique_lock<std::mutex> lock(mutex_);
            wait_turn(lock, id)->second.exclusive = true;
            ++exclusives_;
        }
        std::exception_ptr failure;
        try {
            std::forward<Fn>(fn)();
        } catch (...) {
            failure = std::current_exception();
        }
        std::lock_guard<std::mutex> lock(mutex_);
        // The entry is still there: a close and an open wait for this call, and a retire only marks it.
        entries_.at(id).exclusive = false;
        --exclusives_;
        const ExclusiveEnd end(*this);
        run_locked(id, [&] {
            if (failure) {
                std::rethrow_exception(failure);
            }
        });
    }

    /// Enumeration and info lookups: serialised, no link needed. Never a per-device call: that goes through call().
    /// Waits for every call_exclusive() to return.
    [[nodiscard]] std::unique_lock<std::mutex> lock_unchecked() {
        return once_idle(std::unique_lock<std::mutex>(mutex_));
    }

    template <class Fn>
    decltype(auto) unchecked(Fn&& fn) {
        const auto lock = lock_unchecked();
        return std::forward<Fn>(fn)();
    }

    /// Runs @p fn with @p link as this thread's link for @p id (the innermost wins); holds no lock.
    template <class Fn>
    decltype(auto) with_link(int id, std::uint64_t link, Fn&& fn) {
        const LinkScope scope(this, id, link);
        return std::forward<Fn>(fn)();
    }

    std::size_t open_count(int id) const {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto it = entries_.find(id);
        return it == entries_.end() ? 0 : it->second.open_count;
    }

private:
    struct Entry {
        std::size_t open_count{};
        std::uint64_t link{};  // 0 once retired with a call in flight: no caller's link matches
        std::string serial_at_open;
        std::size_t inflight{};  // call_unserialised() calls running
        bool exclusive{};        // a call_exclusive() runs on this id
        bool retired{};          // closed by the last in-flight or exclusive call
    };
    struct Expected {
        const SharedOpenTable* table;
        int id;
        std::uint64_t link;
    };

    // Pushes this thread's expected link and pops it on any exit.
    class LinkScope {
    public:
        LinkScope(const SharedOpenTable* table, int id, std::uint64_t link) {
            expected_stack().push_back({table, id, link});
        }
        ~LinkScope() { expected_stack().pop_back(); }
        LinkScope(const LinkScope&) = delete;
        LinkScope& operator=(const LinkScope&) = delete;
    };

    // Counts a call_unserialised() out when it returns; the last one out of a retired entry closes it.
    class InFlightGuard {
    public:
        InFlightGuard(SharedOpenTable& table, int id) : table_(table), id_(id) {}
        ~InFlightGuard() {
            std::lock_guard<std::mutex> lock(table_.mutex_);
            const auto it = table_.entries_.find(id_);
            if (it != table_.entries_.end()) {
                --it->second.inflight;
            }
            table_.close_retired_locked();
        }
        InFlightGuard(const InFlightGuard&) = delete;
        InFlightGuard& operator=(const InFlightGuard&) = delete;

    private:
        SharedOpenTable& table_;
        int id_;
    };

    // Ends a call_exclusive(): closes what a loss retired meanwhile and wakes the waiting calls. Built with mutex_
    // held.
    class ExclusiveEnd {
    public:
        explicit ExclusiveEnd(SharedOpenTable& table) : table_(table) {}
        ~ExclusiveEnd() {
            table_.close_retired_locked();
            table_.turn_cv_.notify_all();
        }
        ExclusiveEnd(const ExclusiveEnd&) = delete;
        ExclusiveEnd& operator=(const ExclusiveEnd&) = delete;

    private:
        SharedOpenTable& table_;
    };

    // Caller holds mutex_ through @p lock. Waits while a call_exclusive() runs on @p id, then returns the entry the
    // caller's link names, or refuses as checked_entry() does (the link can be retired during the wait).
    std::map<int, Entry>::iterator wait_turn(std::unique_lock<std::mutex>& lock, int id) {
        auto it = checked_entry(id);
        while (it->second.exclusive) {
            turn_cv_.wait(lock);
            it = checked_entry(id);
        }
        return it;
    }

    // Caller holds mutex_. The entry the caller's link names, or the refusal: no link is a DriverException, a
    // retired or replaced one is NotConnected, both before the SDK is touched.
    std::map<int, Entry>::iterator checked_entry(int id) {
        const auto expected = expected_link(id);
        if (!expected.has_value()) {
            throw AlpacaException("no link for id " + std::to_string(id) + " on this thread",
                                  AlpacaError::DriverException);
        }
        const auto it = entries_.find(id);
        if (*expected == 0 || it == entries_.end() || it->second.retired || it->second.link != *expected) {
            throw AlpacaException("stale link for id " + std::to_string(id), AlpacaError::NotConnected);
        }
        return it;
    }

    // Returns the held lock once no call_exclusive() runs.
    std::unique_lock<std::mutex> once_idle(std::unique_lock<std::mutex> lock) {
        turn_cv_.wait(lock, [this] { return exclusives_ == 0; });
        return lock;
    }

    // Caller holds mutex_. Runs a checked call's body; a loss code retires the entry, and a DriverException from the
    // body (a generic SDK code, or one the wrapper throws itself) on an id the SDK no longer enumerates is a loss too.
    template <class Fn>
    decltype(auto) run_locked(int id, Fn&& fn) {
        try {
            return std::forward<Fn>(fn)();
        } catch (const std::exception& e) {
            if (util::is_link_loss(e)) {
                retire(id);
            } else if (is_generic_failure(e) && unlisted_locked(id)) {
                retire(id);
                throw_unlisted(id, e.what());
            }
            throw;
        }
    }

    static bool is_generic_failure(const std::exception& e) {
        const auto* alpaca = dynamic_cast<const AlpacaException*>(&e);
        return alpaca != nullptr && alpaca->error_code() == AlpacaError::DriverException;
    }

    // Caller holds mutex_, so the enumeration is serialised with every other SDK call. A check that cannot run is
    // no evidence of a pull: the id counts as listed. No bus rescan while a call_exclusive() runs with the mutex
    // released.
    bool unlisted_locked(int id) const {
        if (!ops_.listed || exclusives_ > 0) {
            return false;
        }
        try {
            return !ops_.listed(id);
        } catch (const std::exception&) {
            return false;
        }
    }

    [[noreturn]] static void throw_unlisted(int id, const std::string& failure) {
        throw AlpacaException(failure + "; id " + std::to_string(id) + " is no longer enumerated",
                              AlpacaError::NotConnected);
    }

    static std::vector<Expected>& expected_stack() {
        thread_local std::vector<Expected> stack;
        return stack;
    }

    std::optional<std::uint64_t> expected_link(int id) const {
        const auto& stack = expected_stack();
        for (auto it = stack.rbegin(); it != stack.rend(); ++it) {
            if (it->table == this && it->id == id) {
                return it->link;
            }
        }
        return std::nullopt;
    }

    // Caller holds mutex_.
    Opened open_locked(int id) {
        const auto it = entries_.find(id);
        if (it != entries_.end()) {
            Entry& held = it->second;
            if (held.retired) {
                throw_still_closing(id);
            }
            if (held.serial_at_open.empty()) {
                ++held.open_count;
                return Opened{held.link, {}};
            }
            std::optional<std::string> serial;
            try {
                serial = ops_.read_serial(id);
            } catch (const std::exception& e) {
                if (!util::is_link_loss(e)) {
                    throw;  // nothing proves which unit answers: fail this open, keep the held one
                }
            }
            if (serial == held.serial_at_open) {
                ++held.open_count;
                return Opened{held.link, *serial};
            }
            retire(id);
            if (entries_.count(id) != 0) {
                throw_still_closing(id);
            }
        }
        ops_.real_open(id);
        std::string serial;
        try {
            serial = ops_.read_serial(id);
        } catch (const std::exception& e) {
            if (util::is_link_loss(e)) {
                close_best_effort(id);
                throw;
            }
            // Any other failure: a unit that reports no serial.
        }
        const std::uint64_t link = next_link_++;
        entries_.emplace(id, Entry{1, link, serial});
        return Opened{link, serial};
    }

    // Caller holds mutex_, so nothing can have reopened the id: EAFClose(id) closes the dead handle.
    // An in-flight call_unserialised() defers the close to the last of them (a transfer is never closed under), and so
    // does any running call_exclusive().
    void retire(int id) {
        const auto it = entries_.find(id);
        if (it != entries_.end() && (it->second.inflight > 0 || exclusives_ > 0)) {
            it->second.link = 0;
            it->second.retired = true;
            return;
        }
        entries_.erase(id);
        close_best_effort(id);
    }

    // Caller holds mutex_. Closes the retired entries no running call holds back any more.
    void close_retired_locked() {
        if (exclusives_ > 0) {
            return;
        }
        for (auto it = entries_.begin(); it != entries_.end();) {
            if (!it->second.retired || it->second.inflight > 0) {
                ++it;
                continue;
            }
            const int id = it->first;
            it = entries_.erase(it);
            close_best_effort(id);
        }
    }

    [[noreturn]] static void throw_still_closing(int id) {
        throw AlpacaException("id " + std::to_string(id) + " is still closing after a loss; try again",
                              AlpacaError::InvalidOperation);
    }

    void close_best_effort(int id) {
        try {
            ops_.real_close(id);
        } catch (const std::exception&) {  // NOLINT(bugprone-empty-catch): the unit is gone
            // The SDK may refuse to close what it already dropped.
        }
    }

    Ops ops_;
    mutable std::mutex mutex_;
    std::condition_variable turn_cv_;  // a call_exclusive() returned
    std::size_t exclusives_{};         // call_exclusive() calls running, on any id
    std::map<int, Entry> entries_;
    std::uint64_t next_link_{1};
};

}  // namespace alpacacore::vendor::zwo
