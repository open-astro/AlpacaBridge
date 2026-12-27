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

#include <alpacacore/util/link_epoch.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/ttl_status_cache.h>

#include <algorithm>
#include <chrono>
#include <exception>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

namespace alpacacore::util {

/**
 * @brief Decision 0009 rule 2(b) for a driver with no poll: a status fault that has stood for the staleness bound is
 *        a lost link (issue #3776). One wording, one latch-log-close order, for every driver that used to write both.
 *
 * Three steps, each usable alone:
 * - stale_fault_reason(): the loss reason a client reads (rule 5). Every adopter uses it, the serial sessions and the
 *   Gemini PDH poll included, which keep their own latch and port release.
 * - latch_lost_link(): the loss itself for a LostLinkLatch driver, whatever the evidence (a stale fault or a removal).
 * - lose_link_if_fault_stale(): the two together over a TtlStatusCache.
 *
 * Locking: these take the cache's leaf fault mutex and the latch's leaf mutex, one after the other, and run the
 * driver's close step with neither held. The caller holds its I/O lock, so no device call is in flight.
 */

/// CWE-117: device and SDK text reaches a client and the log with its control characters replaced.
inline std::string printable_device_text(std::string text) {
    std::replace_if(
        text.begin(), text.end(), [](char ch) { return static_cast<unsigned char>(ch) < 0x20 || ch == 0x7f; }, '?');
    return text;
}

/// The loss reason for a status fault that stood for @p bound: who, for how long, the fault, and what to do.
inline std::string stale_fault_reason(std::string_view unit, std::string fault,
                                      std::chrono::seconds bound = kLinkStalenessBound) {
    return std::string(unit) + " gave no good status reply for " + std::to_string(bound.count()) + " s (" +
           printable_device_text(std::move(fault)) + "); Connect again when it answers";
}

/// Closes the link if @p captured is still its open word, keeps @p reason and stamps @p now in one step (rules 3 and
/// 5), logs the reason once as a WARN, then runs @p close: best effort, the loss stands whatever the close does.
/// True when this call lost the link; false, with nothing logged or closed, when a Connect, a Disconnect or an
/// earlier loss got there first.
/// @p close is a std::function, not a template: clang's thread-safety check would otherwise look inside it and ask
/// this header to hold the caller's I/O lock by name.
inline bool latch_lost_link(LostLinkLatch& link, LostLinkLatch::Word captured, const std::string& reason,
                            const std::string& log_component, LostLinkLatch::time_point now,
                            const std::function<void()>& close) {
    if (!link.mark_lost(captured, reason, now)) {
        return false;
    }
    ALPACA_LOG_WARN(log_component, reason);
    try {
        close();
    } catch (const std::exception& e) {
        ALPACA_LOG_WARN(log_component, "Close at a lost link failed: " + printable_device_text(e.what()));
    }
    return true;
}

/// latch_lost_link() when @p cache holds a stale fault, with the reason built from it; false otherwise.
template <typename Status>
bool lose_link_if_fault_stale(const TtlStatusCache<Status>& cache, LostLinkLatch& link, LostLinkLatch::Word captured,
                              std::string_view unit, const std::string& log_component, LostLinkLatch::time_point now,
                              const std::function<void()>& close) {
    const std::optional<std::string> fault = cache.stale_fault();
    return fault && latch_lost_link(link, captured, stale_fault_reason(unit, *fault), log_component, now, close);
}

}  // namespace alpacacore::util
