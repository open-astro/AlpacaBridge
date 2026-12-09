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

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/util/error_handling.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <exception>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

namespace alpacacore::util {

/**
 * @brief Positive evidence that a device link is gone (decision 0009 rule 2a).
 *
 * True for an AlpacaException with code NotConnected, which an SDK wrapper throws for a
 * removed, closed or unknown handle; false for everything else (a timeout, a generic or
 * scripted error, InvalidOperation, NotImplemented). Only an error from a device call is
 * evidence: a NotConnected a driver throws for its own closed state is not.
 */
inline bool is_link_loss(const std::exception& e) {
    const auto* alpaca = dynamic_cast<const AlpacaException*>(&e);
    return alpaca != nullptr && alpaca->error_code() == AlpacaError::NotConnected;
}

/**
 * @brief A driver's Connected state as one atomic word: epoch << 1 | open bit (issue #1500).
 *
 * Every Connect and Disconnect calls begin_transition() first (a new epoch, closed), and a
 * Connect calls publish_open() last. An operation loads the word once before its device call;
 * on loss evidence it calls mark_lost() with that word, which closes the link only when the
 * word is still the open word of the same epoch. So a failure captured before a relink, or
 * while closed, never drops the new link, and a loss is applied (and logged) once.
 */
class LinkEpoch {
public:
    using Word = std::uint64_t;

    Word load() const { return word_.load(); }
    bool is_open() const { return is_open(load()); }
    static bool is_open(Word word) { return (word & 1U) != 0; }
    static Word epoch_of(Word word) { return word >> 1U; }

    /// Starts the next epoch, closed. Caller serialises transitions (the driver's transition_mutex_).
    void begin_transition() { word_.store(((epoch_of(load()) + 1U) << 1U)); }

    /// Opens the current epoch and returns the open word.
    Word publish_open() { return word_.fetch_or(1U) | 1U; }

    /// Closes the link if @p captured is still the current open word; true when this call closed it.
    bool mark_lost(Word captured) {
        if (!is_open(captured)) {
            return false;
        }
        return word_.compare_exchange_strong(captured, captured & ~Word{1U});
    }

private:
    std::atomic<Word> word_{0};
};

/**
 * @brief An SDK driver's lost link as one value (issue #3308, decision 0009 rules 3 and 5): the LinkEpoch word, the
 *        reason a lost link refuses with, and when it was lost.
 *
 * A loss closes the word, keeps its reason and stamps the time in one step under the latch's leaf mutex, and a
 * Connect or Disconnect starts its new epoch and clears the reason in one step under the same mutex, so a clear is
 * never followed by an old reason. The stamp is stamped once per outage, kept across a Disconnect (decision 0009
 * Alternative E) and handed to the next Connect. The driver keeps what counts as loss evidence, the reason text, its
 * log line and what it does after a loss.
 */
class LostLinkLatch {
public:
    using Word = LinkEpoch::Word;
    using time_point = std::chrono::steady_clock::time_point;

    Word load() const { return link_.load(); }
    bool is_open() const { return link_.is_open(); }
    static bool is_open(Word word) { return LinkEpoch::is_open(word); }

    /// Closes the link if @p captured is still its open word, keeps @p reason and stamps @p now (the first loss of an
    /// outage wins). True when this call latched the loss: the caller logs it and acts on it, once.
    bool mark_lost(Word captured, std::string reason, time_point now) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!link_.mark_lost(captured)) {
            return false;
        }
        reason_ = std::move(reason);
        if (!lost_at_) {
            lost_at_ = now;
        }
        return true;
    }

    /// Starts a Connect: a new epoch, closed, the reason cleared. Returns the loss stamp, consumed. Caller serialises
    /// transitions (the driver's transition_mutex_) and calls publish_open() when the connect succeeds.
    std::optional<time_point> begin_connect() {
        std::lock_guard<std::mutex> lock(mutex_);
        link_.begin_transition();
        reason_.clear();
        return std::exchange(lost_at_, std::nullopt);
    }

    /// Opens the epoch begin_connect() started and returns the open word.
    Word publish_open() { return link_.publish_open(); }

    /// Starts a Disconnect: a new epoch, closed, the reason cleared; the loss stamp stays for the next Connect.
    void begin_disconnect() {
        std::lock_guard<std::mutex> lock(mutex_);
        link_.begin_transition();
        reason_.clear();
    }

    /// Why the link was lost; empty unless it was lost since the last Connect or Disconnect.
    std::string reason() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return reason_;
    }

    /// The refusal of a closed link: NotConnected with the kept reason, else @p fallback.
    [[noreturn]] void throw_not_connected(std::string_view fallback) const {
        std::string text = reason();
        throw AlpacaException(text.empty() ? std::string(fallback) : text, AlpacaError::NotConnected);
    }

    /// Reads and clears the loss stamp (a driver's consume_link_lost_at_for_testing hook).
    std::optional<time_point> consume_lost_at() {
        std::lock_guard<std::mutex> lock(mutex_);
        return std::exchange(lost_at_, std::nullopt);
    }

private:
    mutable std::mutex mutex_;  // a leaf: takes no other lock and runs no I/O
    LinkEpoch link_;
    std::string reason_;
    std::optional<time_point> lost_at_;
};

}  // namespace alpacacore::util
