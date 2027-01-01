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
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/task_clock.h>

#include <chrono>
#include <exception>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

namespace alpacacore::util {

/**
 * @brief Short-TTL cache of one device status frame for request/response
 *        drivers (open-astro#294).
 *
 * DeviceState and the individual getters each used to round-trip the device
 * once per property. The driver defines a `Status` that one refill fills from
 * a single burst of device I/O; every getter reads a field of it. Within
 * the TTL no device I/O happens at all.
 *
 * Link health (issue #237): a failed refill drops the cached frame, so a dead
 * link never serves values, and `PolledLinkHealth` latches after
 * `fault_threshold` consecutive failures. While latched the refill is still
 * attempted on every read (those reads are the only traffic that can clear
 * the fault), but a failure throws DriverException "<label> communications
 * compromised: ..." instead of the raw error. A good refill clears the latch
 * with no reconnect.
 *
 * Locking: the cache has its own mutex, held across the refill so concurrent
 * readers share one device round trip. Lock order is driver mutex (if held)
 * -> cache mutex -> SDK mutex; the converted adopters (ZWO EAF, CAA, dew switch, ToupTek AAF, ToupTek thermal switch,
 * ZWO EFW, Player One PW, ToupTek AFW) refill under cache mutex -> io_mutex_ -> mutex_ (leaf) and hold no driver lock
 * when they call the cache. Never call get() from inside the refill. fault() and fault_stale() take only
 * `fault_mutex_`, a leaf under the cache mutex (cache mutex -> fault_mutex_), never held across the refill, so a getter
 * that reads it never waits for device I/O (decision 0016); being a leaf, it may also be taken under a driver's I/O
 * lock (the iEFW checks the latch before a move under its io_mutex_).
 *
 * Clock: the TTL reads the TaskClock passed to the constructor (decision 0005), the real
 * steady clock by default; a driver on an injected clock passes it so a test ages the frame with advance().
 * The same clock stamps the moment the fault latches, so fault_stale() can tell a driver when the fault has
 * stood past util::kLinkStalenessBound (decision 0009 rule 2). A driver that never calls fault_stale() sees no
 * change from the stamp.
 * Writers call invalidate() after the write; connect/disconnect call reset().
 */
template <typename Status>
class TtlStatusCache {
public:
    using clock = TaskClock::clock;

    TtlStatusCache(std::string device_label, std::chrono::milliseconds ttl, int fault_threshold = 3,
                   std::string log_component = "Device", const TaskClock& clock = default_task_clock())
        : label_(std::move(device_label)),
          log_component_(std::move(log_component)),
          clock_(&clock),
          ttl_(ttl),
          fault_threshold_(fault_threshold) {}

    template <typename Fetch>
    Status get(Fetch&& fetch) {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto now = clock_->now();
        if (status_.has_value() && (now - filled_at_) < ttl_) {
            return *status_;
        }
        try {
            Status fresh = fetch();
            bool restored = false;
            {
                std::lock_guard<std::mutex> fault_lock(fault_mutex_);
                restored = health_.on_reply();
                fault_ = health_.fault();
            }
            if (restored) {
                ALPACA_LOG_INFO(log_component_, label_ + " communications restored");
            }
            status_ = fresh;
            filled_at_ = clock_->now();
            return fresh;
        } catch (const std::exception& e) {
            status_.reset();
            const auto failed_at = clock_->now();
            std::optional<std::string> latched;
            {
                std::lock_guard<std::mutex> fault_lock(fault_mutex_);
                latched = health_.note_failure(e.what(), fault_threshold_, failed_at);
                fault_ = health_.fault();
            }
            if (latched) {
                ALPACA_LOG_ERROR(log_component_, label_ + " communications compromised: " + *latched);
            } else if (!health_.faulted()) {
                ALPACA_LOG_WARN(log_component_, label_ + " status read failed: " + e.what() + " (" +
                                                    std::to_string(health_.consecutive_failures()) + " consecutive)");
            }
            throw_if_faulted();
            throw;
        }
    }

    /// The latched fault reason, empty while the link is healthy. For writable
    /// device settings held in driver memory, which must not be served either.
    /// Never waits on a refill: it can show the state from before a refill that is in flight.
    std::string fault() const {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        return fault_;
    }

    /// Drivers call this before a write or move, never before a stop (decision 0009 rule 1).
    void throw_if_faulted() const {
        if (const auto reason = fault(); !reason.empty()) {
            throw AlpacaException(label_ + " communications compromised: " + reason, AlpacaError::DriverException);
        }
    }

    /// True once the latched fault has stood, with no good refill, for at least `bound` on the cache's clock
    /// (decision 0009 rule 2: past util::kLinkStalenessBound the link counts as lost; the driver acts on it).
    /// False while healthy and after reset(). Like fault(), it takes only `fault_mutex_` and never waits on a refill.
    bool fault_stale(std::chrono::nanoseconds bound = kLinkStalenessBound) const {
        const auto now = clock_->now();
        std::lock_guard<std::mutex> lock(fault_mutex_);
        return health_.fault_stale(now, bound);
    }

    /// The latched fault text once it is stale (fault_stale()), else nothing: the check and the text in one step under
    /// `fault_mutex_`, so a refill that finishes between two separate reads cannot pair a stale verdict with the text
    /// of another fault, or with none (#3776).
    std::optional<std::string> stale_fault(std::chrono::nanoseconds bound = kLinkStalenessBound) const {
        const auto now = clock_->now();
        std::lock_guard<std::mutex> lock(fault_mutex_);
        return health_.fault_stale(now, bound) ? std::optional<std::string>(fault_) : std::nullopt;
    }

    /// After a write that changes device state: the next read goes to the device.
    /// This drops only the frame. The driver checks the latch before sending the command.
    void invalidate() {
        std::lock_guard<std::mutex> lock(mutex_);
        status_.reset();
    }

    /// Invalidates at the end of its scope. Declared before a move or a stop is sent, so the frame is dropped also when
    /// the call throws: a command whose reply was lost may have started or stopped the device (issue #3922).
    struct [[nodiscard]] InvalidateOnExit {
        TtlStatusCache& cache;
        explicit InvalidateOnExit(TtlStatusCache& c) : cache(c) {}
        ~InvalidateOnExit() { cache.invalidate(); }
        InvalidateOnExit(const InvalidateOnExit&) = delete;
        InvalidateOnExit& operator=(const InvalidateOnExit&) = delete;
    };
    InvalidateOnExit invalidate_on_exit() { return InvalidateOnExit(*this); }

    /// At connect and disconnect: drop the frame and the link-health record.
    void reset() {
        std::lock_guard<std::mutex> lock(mutex_);
        status_.reset();
        std::lock_guard<std::mutex> fault_lock(fault_mutex_);
        health_.reset();
        fault_ = health_.fault();
    }

private:
    std::string label_;
    std::string log_component_;
    const TaskClock* clock_;
    std::chrono::milliseconds ttl_;
    int fault_threshold_;
    mutable std::mutex mutex_;
    std::optional<Status> status_;
    clock::time_point filled_at_{};
    mutable std::mutex fault_mutex_;
    // Written under mutex_ AND fault_mutex_, so either lock reads it: get() reads the failure count under mutex_
    // alone, fault_stale() reads the latch under fault_mutex_ alone.
    PolledLinkHealth health_;
    std::string fault_;  // health_.fault(), copied under fault_mutex_ with each change
};

}  // namespace alpacacore::util
