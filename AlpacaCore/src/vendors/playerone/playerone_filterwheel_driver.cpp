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

#include <alpacacore/async_connectable.h>
#include <alpacacore/util/device_name.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/filterwheel_slots.h>
#include <alpacacore/util/link_epoch.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/ttl_status_cache.h>
#include <alpacacore/vendor/playerone/playerone_filterwheel_driver.h>
#include <alpacacore/vendor/playerone/playerone_pw_wrapper.h>
#include <alpacacore/version.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <utility>

namespace alpacacore::vendor::playerone {

class PlayerOnePWFilterWheelDriver : public FilterWheelDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    // Decision 0009 rule 5: the one fault text. While lost, the loss reason, kept until the next Connect or
    // Disconnect; otherwise the Position cache's latched fault, empty while healthy.
    std::string get_link_fault() const override {
        if (std::string reason = link_.reason(); !reason.empty()) {
            return reason;
        }
        return status_cache_.fault();
    }

    PlayerOnePWFilterWheelDriver(int device_number, int wheel_index, PlayerOnePWSDK& sdk, util::TaskClock& clock)
        : AsyncConnectable("PlayerOne"),
          sdk_(sdk),
          clock_(clock),
          device_number_(device_number),
          wheel_index_(wheel_index),
          handle_(-1),
          wheel_info_(),
          wheel_info_valid_(false),
          // The TTL and the fault stamp read the injected clock (decision 0005), so a test ages both with advance().
          status_cache_("Player One PW", kStatusTtl, 3, "PlayerOne", clock) {}

    ~PlayerOnePWFilterWheelDriver() override {
        // Blocks new connection tasks, then joins the in-flight one — MUST be
        // first, before members the task touches are destroyed (base contract).
        shutdown_connection();
        if (link_.is_open()) {
            try {
                // Qualified: virtual dispatch is gone in a destructor anyway;
                // saying so explicitly keeps clang-analyzer's VirtualCall happy.
                PlayerOnePWFilterWheelDriver::set_connected(false);
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN("PlayerOne", "Error during PW destruction: " + std::string(e.what()));
            }
        }
    }

    int get_device_number() const override { return device_number_; }

    std::string get_name() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (wheel_info_valid_ && !wheel_info_.name.empty()) {
            return util::branded_name("Player One", wheel_info_.name);
        }
        return "Player One Phoenix Wheel";
    }

    DeviceType get_device_type() const override { return DeviceType::FilterWheel; }

    std::string fallback_unique_id() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (wheel_info_valid_ && !wheel_info_.serial_number.empty()) {
            return "PlayerOne_PW_SN_" + wheel_info_.serial_number;
        }
        return "PlayerOne_PW_" + std::to_string(device_number_);
    }

    std::string get_description() const override { return "Player One Phoenix Filter Wheel Driver"; }

    std::string get_driver_info() const override { return "AlpacaCore Player One Phoenix Filter Wheel Driver"; }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    int get_interface_version() const override { return 3; }

    bool get_connected() const override { return util::LostLinkLatch::is_open(link_.load()); }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    void set_connected(bool connected) override {
        // transition_mutex_ spans the whole call and no getter takes it: the connect handshake
        // below runs under it and the I/O lock, never under mutex_ (decision 0016).
        std::lock_guard<std::mutex> transition(transition_mutex_);
        // Base gates BEFORE the idempotency check: a sync disconnect during an
        // in-flight connect looks idempotent (both sides see disconnected) and
        // would be silently dropped without the record; a connect must honor a
        // newer pending disconnect by staying down.
        if (!connected && record_disconnect_if_connect_in_flight(link_.is_open())) {
            return;
        }
        if (connected && consume_pending_disconnect(link_.is_open())) {
            return;
        }
        // A Disconnect of a lost link (Connected already reads false) still runs: it drops the kept loss reason
        // (decision 0009 rule 5).
        if (connected == link_.is_open() && (connected || link_.reason().empty())) {
            return;
        }

        auto& sdk = sdk_;
        if (connected) {
            // A new epoch first, the loss reason cleared with it (decision 0009 rule 5): a read that captured the
            // old link can no longer drop this one. The relink consumes the loss stamp (rule 3).
            (void)link_.begin_connect();
            {
                std::lock_guard<std::mutex> io(io_mutex_);
                PlayerOnePWInfo info;
                const int handle = resolve_handle(info);
                sdk.open_wheel(handle);
                try {
                    seed_slot_data(handle, info);
                } catch (...) {
                    {
                        std::lock_guard<std::mutex> lock(mutex_);
                        handle_ = -1;
                    }
                    sdk.close_wheel(handle);
                    throw;
                }
            }
            // After the I/O lock is released: the cache lock is taken before it, never inside it.
            status_cache_.reset();
            link_.publish_open();
            return;
        }

        // Clear driver state before the SDK close: if the close throws (e.g.
        // device unplugged) the error still surfaces, but the driver must not
        // stay half-connected.
        link_.begin_disconnect();  // the loss stamp stays for the next Connect (decision 0009 Alternative E)
        int close_handle = -1;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            close_handle = handle_;
            handle_ = -1;
            wheel_info_ = {};
            wheel_info_valid_ = false;
            slots_.clear_slot_count();
        }
        status_cache_.reset();
        if (close_handle >= 0) {
            // Waits for an exchange in flight: the handle is never closed under one.
            std::lock_guard<std::mutex> io(io_mutex_);
            sdk.close_wheel(close_handle);
        }
    }

    int get_position() const override {
        ensure_connected();
        // The session this read belongs to: a staleness loss below drops only this one, never a link a Connect
        // opened since.
        const auto captured = link_.load();
        if (after_connected_check_for_testing_) {
            after_connected_check_for_testing_();
        }
        const int handle = handle_value();
        Status status;
        try {
            status = fetch_status(handle, captured);
        } catch (const std::exception&) {
            // Decision 0009 rule 2(b), issue #3253: a fault that has stood past the staleness bound is a lost link,
            // found here by the next failed read (the driver has no poll of its own).
            {
                std::lock_guard<std::mutex> io(io_mutex_);
                lose_link_if_fault_stale_locked(captured);
            }
            if (!link_.reason().empty()) {
                throw_closed();  // lost, here or by another caller: NotConnected, not the cache's DriverException
            }
            throw;
        }
        if (status.closed) {
            throw_closed();
        }
        if (status.position == kMovingPosition) {
            // A moving frame is never held: the next poll sees the move end at once.
            status_cache_.invalidate();
        }
        return status.position;
    }

    void set_position(int position) override {
        // Range validation precedes the connection check (ASCOM precedence, per
        // driver-lifecycle.instructions.md): a negative position is unconditionally invalid, so it is
        // InvalidValue even while disconnected. The upper bound depends on the
        // slot count (unknown until connect), so it is checked below under the lock.
        if (position < 0) {
            throw AlpacaException("Filter position out of range", AlpacaError::InvalidValue);
        }
        ensure_connected();
        if (after_connected_check_for_testing_) {
            after_connected_check_for_testing_();
        }
        const auto captured = link_.load();
        int handle = -1;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            // Check the disconnect sentinel first so a concurrent disconnect yields
            // NotConnected, not a generic DriverException (matches get_position).
            if (handle_ < 0) {
                throw AlpacaException("Filter wheel handle not set", AlpacaError::NotConnected);
            }
            // A handle publishes with wheel_info_ and its slot count, which seed_slot_data() checked is positive.
            if (position >= wheel_info_.position_count) {
                throw AlpacaException("Filter position out of range", AlpacaError::InvalidValue);
            }
            handle = handle_;
        }
        try {
            std::lock_guard<std::mutex> io(io_mutex_);
            // Race (invariant B4 i): mutex_ was released after validation, so a disconnect can win the I/O
            // lock first and close the wheel; moving a closed handle would be a use-after-close. Re-check here.
            ensure_connected();
            sdk_.goto_position(handle, position);
        } catch (const AlpacaException& e) {
            // A refused or half-done move leaves the cached frame untrusted.
            status_cache_.invalidate();
            if (util::is_link_loss(e)) {
                // Decision 0009 rule 2(a), issue #3644: the wrapper found the wheel gone from USB before the SDK
                // call. The move loses the link at once.
                {
                    std::lock_guard<std::mutex> io(io_mutex_);
                    (void)lose_link_locked(captured, removal_reason(e.what()));
                }
                throw_closed();
            }
            throw;
        } catch (...) {
            status_cache_.invalidate();
            throw;
        }
        status_cache_.invalidate();
    }

    std::vector<int> get_focus_offsets() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return slots_.offsets();
    }

    void set_focus_offsets(const std::vector<int>& offsets) override {
        std::lock_guard<std::mutex> lock(mutex_);
        slots_.set_offsets(offsets);
    }

    std::vector<std::string> get_names() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return slots_.names();
    }

    void set_names(const std::vector<std::string>& names) override {
        std::lock_guard<std::mutex> lock(mutex_);
        slots_.set_names(names);
    }

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return link_.consume_lost_at();
    }

    void set_after_connected_check_for_testing(std::function<void()> hook) {
        after_connected_check_for_testing_ = std::move(hook);
    }

private:
    void ensure_connected() const {
        if (!link_.is_open()) {
            throw_closed();
        }
    }

    // NotConnected with the kept loss reason (decision 0009 rule 5), else the plain text.
    [[noreturn]] void throw_closed() const { link_.throw_not_connected("Filter wheel not connected"); }

    // Decision 0009 rule 2(b), issue #3253 (the ZWO EFW shape): a Position fault that has stood for
    // util::kLinkStalenessBound on the task clock, with no good read since it latched, is a lost link (rule 3):
    // Connected false, members NotConnected, DeviceState empty, the wheel closed here, the reason kept for
    // get_link_fault() until the next Connect or Disconnect, one WARN. Caller holds io_mutex_ (no device call is in
    // flight) and no other driver lock. @p captured is the link word the read loaded before its refill, so a Connect
    // or Disconnect since then makes mark_lost() refuse and the new session is never dropped on the old one's fault.
    void lose_link_if_fault_stale_locked(util::LostLinkLatch::Word captured) const {
        if (!status_cache_.fault_stale()) {
            return;
        }
        const std::string seconds = std::to_string(util::kLinkStalenessBound.count());
        (void)lose_link_locked(captured, "Player One PW did not answer for " + seconds + " s (" +
                                             status_cache_.fault() + "); Connect again when it answers");
    }

    // The loss reason for removal evidence (decision 0009 rule 5): what showed it and what to do.
    static std::string removal_reason(const std::string& evidence) {
        return "Player One PW was removed (" + evidence + "); Connect again when it is back";
    }

    // Decision 0009 rule 3: Connected false, members NotConnected, DeviceState empty, the wheel closed here, the
    // reason kept for get_link_fault() until the next Connect or Disconnect, the stamp taken once on the task clock,
    // one WARN. Caller holds io_mutex_ (no device call is in flight) and no other driver lock. @p captured is the link
    // word loaded before the device call, so a Connect or Disconnect since then makes mark_lost() refuse and the new
    // session is never dropped on the old one's fault. Returns whether it lost the link.
    bool lose_link_locked(util::LostLinkLatch::Word captured, const std::string& reason) const {
        // Decision 0009 rules 3 and 5: the reason and the task-clock stamp are latched with the loss, in one step.
        if (!link_.mark_lost(captured, reason, clock_.now())) {
            return false;
        }
        ALPACA_LOG_WARN("PlayerOne", "Player One PW lost: " + reason);
        int handle = -1;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            handle = std::exchange(handle_, -1);
        }
        // Close it now, best effort: the loss stands whatever the close does. The wheel may still be attached (a
        // stale fault, not a removal); on a removed wheel the SDK's close only drains and closes its file (it sends no
        // command, so it cannot reach the reopen that crashes, #3644).
        if (handle >= 0) {
            try {
                sdk_.close_wheel(handle);
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN("PlayerOne", std::string("PW close at a lost link failed: ") + e.what());
            }
        }
        return true;
    }

    // Caller holds io_mutex_ (the enumeration is a device call). Publishes nothing: seed_slot_data
    // stores the info at the end of a successful connect (decision 0016 rule 3).
    int resolve_handle(PlayerOnePWInfo& out_info) {
        auto wheels = sdk_.enumerate_wheels();
        if (wheels.empty()) {
            ALPACA_LOG_WARN("PlayerOne", "No Player One filter wheels detected by SDK");
            throw AlpacaException("No Player One filter wheels detected", AlpacaError::NotConnected);
        }
        if (wheel_index_ < 0 || wheel_index_ >= static_cast<int>(wheels.size())) {
            ALPACA_LOG_WARN("PlayerOne", "Filter wheel index out of range: " + std::to_string(wheel_index_) +
                                             " (count=" + std::to_string(wheels.size()) + ")");
            throw AlpacaException("Filter wheel index not found", AlpacaError::InvalidValue);
        }
        out_info = wheels[static_cast<std::size_t>(wheel_index_)];
        return out_info.handle;
    }

    int handle_value() const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (handle_ < 0) {
            throw AlpacaException("Filter wheel handle not set", AlpacaError::NotConnected);
        }
        return handle_;
    }

    // The Phoenix Wheel stores per-slot filter aliases and focus offsets in the
    // wheel itself. Use them as defaults at connect; names/offsets supplied via
    // config (set_names/set_focus_offsets) take precedence. Caller holds io_mutex_: the SDK reads run
    // off mutex_, and the result (with handle_) publishes under it.
    void seed_slot_data(int handle, const PlayerOnePWInfo& info) {
        std::size_t slots = 0;
        bool want_names = false;
        bool want_offsets = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (info.position_count <= 0) {
                throw AlpacaException("Filter wheel reported no filter positions", AlpacaError::DriverException);
            }
            slots = static_cast<std::size_t>(info.position_count);
            want_names = slots_.names().empty();
            want_offsets = slots_.offsets().empty();
        }
        auto& sdk = sdk_;

        std::vector<std::string> aliases;
        if (want_names) {
            aliases.assign(slots, std::string());
            for (std::size_t i = 0; i < slots; ++i) {
                try {
                    aliases[i] = sdk.get_filter_alias(handle, static_cast<int>(i));
                } catch (const std::exception& e) {
                    ALPACA_LOG_WARN("PlayerOne", "PW filter alias unavailable for slot " + std::to_string(i) + ": " +
                                                     std::string(e.what()));
                }
            }
        }
        std::vector<int> offsets;
        if (want_offsets) {
            offsets.assign(slots, 0);
            for (std::size_t i = 0; i < slots; ++i) {
                try {
                    offsets[i] = sdk.get_focus_offset(handle, static_cast<int>(i));
                } catch (const std::exception& e) {
                    ALPACA_LOG_WARN("PlayerOne", "PW focus offset unavailable for slot " + std::to_string(i) + ": " +
                                                     std::string(e.what()));
                }
            }
        }

        // Identity and limits publish here with handle_, at the end of connect: a connect that throws
        // earlier leaves the pre-connect values.
        std::lock_guard<std::mutex> lock(mutex_);
        handle_ = handle;
        wheel_info_ = info;
        wheel_info_valid_ = true;
        slots_.seed_names(std::move(aliases));
        slots_.seed_offsets(std::move(offsets));
        slots_.publish_slot_count(info.position_count, "PlayerOne");
    }

    // One refill reads one device value. closed: a disconnect won the I/O lock (not a frame, not a link failure).
    struct Status {
        bool closed{};
        int position{};
    };

    // One Position frame of @p handle from the cache. The refill runs under the cache's own mutex, then the I/O lock
    // (lock order: cache mutex, I/O lock, mutex_), so it must not take mutex_ and no caller may hold mutex_ or the
    // I/O lock around the cache.
    // A link loss from the wrapper (the wheel gone from USB, issue #3644) loses the link inside the refill (decision
    // 0009 rule 2(a)) and returns a closed frame, as a disconnect does: no further SDK call reaches the removed wheel.
    Status fetch_status(int handle, util::LostLinkLatch::Word captured) const {
        return status_cache_.get([this, handle, captured] {
            std::lock_guard<std::mutex> io(io_mutex_);
            Status fresh;
            if (!link_.is_open()) {
                // A disconnect that won the I/O lock has closed the wheel. Returning (not throwing) keeps it
                // out of the link-health count; the disconnect's reset() drops this frame.
                fresh.closed = true;
                return fresh;
            }
            try {
                fresh.position = sdk_.get_position(handle);
            } catch (const AlpacaException& e) {
                if (!util::is_link_loss(e)) {
                    throw;  // a fault: the cache counts it toward the latch
                }
                (void)lose_link_locked(captured, removal_reason(e.what()));
                fresh.closed = true;
                return fresh;
            } catch (const std::exception& e) {
                // Convert a vendor failure to AlpacaException (AGENTS.md); the cache counts it either way.
                throw AlpacaException(e.what(), AlpacaError::DriverException);
            }
            return fresh;
        });
    }

    static constexpr std::chrono::milliseconds kStatusTtl{100};
    static constexpr int kMovingPosition = -1;  // the SDK's value while the wheel moves

    PlayerOnePWSDK& sdk_;
    util::TaskClock& clock_;
    std::function<void()> after_connected_check_for_testing_;  // set before any call; see the free function
    int device_number_;
    int wheel_index_;
    // Under mutex_; mutable: a staleness loss found by the const Position getter closes the wheel.
    mutable int handle_;
    PlayerOnePWInfo wheel_info_;
    bool wheel_info_valid_;
    // Under mutex_: names, offsets and the slot count they are checked against (issue #1991).
    util::FilterWheelSlots slots_;
    // Connected, the loss reason (decision 0009 rule 5) and the loss stamp (rule 3): begin_connect(),
    // begin_disconnect() and publish_open() in set_connected(), mark_lost() on a fault past the staleness bound.
    mutable util::LostLinkLatch link_;
    // Lock order: transition_mutex_, then the status cache's mutex, then io_mutex_, then mutex_ (a leaf:
    // short state reads and writes, never held across an SDK call), then the SDK wrapper's own mutex.
    // transition_mutex_ spans set_connected() only and no getter takes it; io_mutex_ serialises the
    // device transactions (connect, close, move, the Position refill). Never take the cache mutex
    // (reset/invalidate) while holding io_mutex_ or mutex_.
    std::mutex transition_mutex_;
    mutable std::mutex io_mutex_;
    mutable std::mutex mutex_;
    mutable util::TtlStatusCache<Status> status_cache_;
};

std::unique_ptr<FilterWheelDriver> create_playerone_filterwheel(int device_number, int wheel_index) {
    return create_playerone_filterwheel(device_number, wheel_index, PlayerOnePWSDKWrapper::instance());
}

std::unique_ptr<FilterWheelDriver> create_playerone_filterwheel(int device_number, int wheel_index, PlayerOnePWSDK& sdk,
                                                                util::TaskClock& clock) {
    return std::make_unique<PlayerOnePWFilterWheelDriver>(device_number, wheel_index, sdk, clock);
}

std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(FilterWheelDriver& driver) {
    return dynamic_cast<PlayerOnePWFilterWheelDriver&>(driver).consume_link_lost_at_for_testing();
}

void set_after_connected_check_for_testing(FilterWheelDriver& driver, std::function<void()> hook) {
    dynamic_cast<PlayerOnePWFilterWheelDriver&>(driver).set_after_connected_check_for_testing(std::move(hook));
}

}  // namespace alpacacore::vendor::playerone
