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
#include <alpacacore/util/auto_detect.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/filterwheel_slots.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/vendor/wandererastro/wandererastro_filterwheel_driver.h>
#include <alpacacore/vendor/wandererastro/wandererastro_filterwheel_protocol_wrapper.h>
#include <alpacacore/version.h>

#include <atomic>
#include <chrono>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace alpacacore::vendor::wandererastro {

namespace {

// A commanded move that has not reported its slot by then has failed (issue #3469): the wheel keeps streaming its old
// slot when its 12 V is off, so the silence limit never fires and Position would read -1 forever. The longest move
// seen is 19.1 s, the first after a connect, which homes first (SFW36S, #2145); the wrapper's move silence limit
// (kFilterWheelMoveSilenceMs) is the same 30 s.
constexpr auto kMoveArrivalTimeout = std::chrono::seconds(30);

}  // namespace

class WandererFilterWheelDriver : public FilterWheelDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    WandererFilterWheelDriver(int device_number, FilterWheelConnectionConfig config,
                              util::TaskClock& clock = util::default_task_clock())
        : AsyncConnectable("WandererAstro"),
          device_number_(device_number),
          config_(std::move(config)),
          connected_(false),
          clock_(clock),
          protocol_(clock) {
        // The whole Wanderer lineup is 8-slot, so the count is published at
        // construction and never cleared: names and offsets are length-checked
        // even while disconnected (unlike SDK-enumerated wheels, issue #1991).
        slots_.publish_slot_count(kFilterWheelSlotCount, "WandererAstro");
    }

    ~WandererFilterWheelDriver() override {
        // Blocks new connection tasks, then joins the in-flight one — MUST be
        // first, before members the task touches are destroyed (base contract).
        shutdown_connection();
        if (connected_.load()) {
            // Tear down directly rather than via the virtual set_connected(),
            // which must not be dispatched during destruction. The wrapper's
            // disconnect() does not throw: it joins its own thread, takes its
            // own locks and closes through the noexcept SerialLink::close().
            protocol_.disconnect();
            connected_.store(false);
        }
    }

    // --- Common Alpaca device interface ---

    int get_device_number() const override { return device_number_; }

    std::string get_name() const override {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (model_ == "WSFW368") {
            return "WandererAstro SFW36S";
        }
        if (model_ == "WSFW508") {
            return "WandererAstro SFW50";
        }
        return "WandererAstro Filter Wheel";
    }

    DeviceType get_device_type() const override { return DeviceType::FilterWheel; }

    std::string fallback_unique_id() const override {
        return "WANDERERASTRO_FILTERWHEEL_" + std::to_string(device_number_);
    }

    std::string get_description() const override { return "WandererAstro SFW Filter Wheel Driver"; }

    std::string get_driver_info() const override { return "AlpacaCore WandererAstro FilterWheel Driver"; }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    // Firmware date (YYYY-MM-DD), cached in the protocol wrapper from the first
    // streamed status frame and cleared there on disconnect. Surfaced in the
    // web UI only, never in DriverInfo.
    std::optional<std::string> get_device_firmware() const override { return protocol_.get_firmware_date(); }

    int get_interface_version() const override { return 3; }

    // Connected follows the serial link (decision 0009, issue #1988): once the
    // wrapper has lost the link (a hangup, or a fault standing past
    // util::kLinkStalenessBound) it has released the port. Both reads are
    // lock-free.
    bool get_connected() const override { return connected_.load() && protocol_.link_alive(); }

    // Decision 0009 point 5: the fault text while faulted, the loss reason
    // after a loss until the next Connect or Disconnect.
    std::string get_link_fault() const override {
        const auto fault = protocol_.link_fault();
        return fault ? *fault : std::string{};
    }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return protocol_.consume_link_lost_at();
    }

    void set_connected(bool connected) override {
        // Serialize the whole connect/disconnect transition (see the cover
        // driver: without this, concurrent disconnects would join the wrapper's
        // reader thread twice — undefined behavior).
        std::lock_guard<std::mutex> transition(transition_mutex_);
        const bool live = get_connected();
        // Base gates BEFORE the idempotency check: a sync disconnect during an
        // in-flight connect looks idempotent and would be silently dropped
        // without the record; a connect must honor a newer pending disconnect.
        // The disconnect gate reads the raw flag, so a lost link still runs
        // the teardown; the connect gate reads the link-aware value, so
        // Connect over a lost link reconnects (decision 0009 point 4).
        if (!connected && record_disconnect_if_connect_in_flight(connected_.load())) {
            return;
        }
        // Over a lost link the pending disconnect is consumed here without a
        // teardown, so the raw connected_ may stay true. That is harmless: the
        // port is already released, Connected reads false, and the next
        // Disconnect or Connect runs teardown().
        if (connected && consume_pending_disconnect(live)) {
            return;
        }
        if (connected ? live : !connected_.load()) {
            return;
        }
        if (connected) {
            if (connected_.load()) {
                teardown();  // a lost link: drop it before reconnecting, never reopen it as it was
            }
            // Resolve an auto-detect request here (on the background connection
            // thread), not at registration. A local copy keeps config_ as the
            // durable intent so a later reconnect re-scans.
            FilterWheelConnectionConfig effective = config_;
            if (effective.serial_port.empty() && effective.auto_detect_index >= 0) {
                auto ports =
                    enumerate_wanderer_filterwheel_ports(static_cast<std::size_t>(effective.auto_detect_index) + 1);
                if (ports.empty()) {
                    throw AlpacaException(util::serial_auto_detect_failed_message("Wanderer filter wheel"),
                                          AlpacaError::NotConnected);
                }
                if (effective.auto_detect_index >= static_cast<int>(ports.size())) {
                    throw AlpacaException("Filter wheel index " + std::to_string(effective.auto_detect_index) +
                                              " out of range (detected " + std::to_string(ports.size()) + ")",
                                          AlpacaError::NotConnected);
                }
                const auto& port = ports[static_cast<std::size_t>(effective.auto_detect_index)];
                ALPACA_LOG_INFO("WandererAstro", "Auto-detected " + port.model + " at " + port.port_path);
                effective.serial_port = port.port_path;
                effective.scan_frame = port.scan_frame;  // the scan's frame seeds the Connect while fresh
                effective.scan_frame_at = port.scan_frame_at;
            }
            // A saved serial entry with no port (#508 item 1) is registered so it stays listed;
            // refuse here, in words an operator can act on, instead of opening "".
            if (effective.serial_port.empty()) {
                throw AlpacaException(
                    "WandererAstro filter wheel: portPath is required when connectionType is 'serial' (or use 'auto').",
                    AlpacaError::NotConnected);
            }
            const std::string model = protocol_.connect(effective);
            if (!protocol_.link_alive()) {
                // The port died before the session was published: fail this
                // connect. disconnect() also clears the loss reason, so a
                // connect that never completed leaves get_link_fault() empty.
                // A loss after this check fails the calibrate below, or reads
                // as Connected false once published (decision 0009 point 4).
                protocol_.disconnect();
                throw AlpacaException("Wanderer filter wheel link lost during connect", AlpacaError::NotConnected);
            }
            try {
                // Home the wheel once per connect, matching the vendor's INDI
                // reference. Fire-and-forget: the wheel does not move on it,
                // it homes at the start of the next move instead (SFW36S,
                // 2026-12-05, #2145), and no move target is recorded, so
                // Position simply reports the live slot.
                protocol_.calibrate();
                std::lock_guard<std::mutex> lock(state_mutex_);
                model_ = model;
                moving_ = false;
                target_slot_ = 0;
                move_fault_.clear();  // the one clear on the connect path: Position is NotConnected until here
            } catch (...) {
                // The calibrate command never reached the wheel — undo the
                // protocol connect so the open port and reader thread aren't
                // leaked while the driver still reports disconnected.
                protocol_.disconnect();
                throw;
            }
            connected_.store(true);
            ALPACA_LOG_INFO("WandererAstro", "Filter wheel connected");
        } else {
            teardown();
            ALPACA_LOG_INFO("WandererAstro", "Filter wheel disconnected");
        }
    }

    // --- FilterWheel interface ---

    int get_position() const override {
        ensure_connected();
        ensure_link_up();  // -1 would masquerade as "moving" (issue #237)
        // The status is read under the lock a move command holds, so it is never older than the target it is held to.
        std::lock_guard<std::mutex> lock(state_mutex_);
        const FilterWheelStatus s = protocol_.get_status();
        // The wheel is silent while it moves, so a slot from before the command is where it started, never an arrival
        // (issue #3912).
        const bool arrived = s.valid && s.since_move && s.position == target_slot_;
        // A move that failed keeps its error until the next move or a reconnect (the ASCOM async rule), never -1.
        if (!move_fault_.empty()) {
            throw AlpacaException(move_fault_, AlpacaError::DriverException);
        }
        if (moving_ && !arrived && clock_.now() - move_started_at_ > kMoveArrivalTimeout) {
            fail_move_locked(s);
        }
        // ASCOM: Position is -1 while the wheel is moving. So is a frame the
        // link fault invalidated after ensure_link_up() read the link: report
        // "moving/unknown" per the IFilterWheel contract rather than invent a slot.
        if (!s.valid || (moving_ && !arrived)) {
            return -1;
        }
        if (moving_) {
            // Arrived: latch idle so a later out-of-band position change (e.g.
            // a manual recalibration) is reported as the live slot, not as a
            // never-ending move.
            moving_ = false;
        }
        return s.position - 1;  // wire is 1-based, Alpaca is 0-based
    }

    void set_position(int position) override {
        // The slot count is fixed for the whole lineup, so the full range is
        // validated before the connection check (ASCOM precedence: an
        // out-of-range position is unconditionally invalid).
        if (position < 0 || position >= kFilterWheelSlotCount) {
            throw AlpacaException("Filter position out of range", AlpacaError::InvalidValue);
        }
        ensure_connected();
        ensure_link_up();
        const int target = position + 1;  // Alpaca 0-based -> wire 1-based
        // Hold state_mutex_ across the write so the move target and the command
        // can't be separated by a concurrent set_position (lock order is always
        // state_mutex_ -> protocol mutex; the protocol never calls back).
        std::lock_guard<std::mutex> lock(state_mutex_);
        const FilterWheelStatus s = protocol_.get_status();
        // At rest on this slot, or arrived there on a move whose end no Position read has met yet.
        if (s.valid && s.since_move && s.position == target && (!moving_ || target_slot_ == target)) {
            moving_ = false;
            move_fault_.clear();  // a new move, already done: the last one's failure no longer stands
            return;               // already there — the wheel ignores same-slot moves anyway
        }
        const bool prev_moving = moving_;
        const int prev_target = target_slot_;
        const auto prev_started_at = move_started_at_;
        std::string prev_fault = move_fault_;  // a copy: the clear below is what ends the old failure
        moving_ = true;
        target_slot_ = target;
        move_started_at_ = clock_.now();
        move_fault_.clear();
        try {
            protocol_.select_filter(target);
        } catch (...) {
            // The command never reached the wheel — restore the prior state so
            // Position doesn't report a move that never started.
            moving_ = prev_moving;
            target_slot_ = prev_target;
            move_started_at_ = prev_started_at;
            move_fault_ = prev_fault;
            throw;
        }
    }

    std::vector<int> get_focus_offsets() const override {
        std::lock_guard<std::mutex> lock(state_mutex_);
        return slots_.offsets();
    }

    void set_focus_offsets(const std::vector<int>& offsets) override {
        std::lock_guard<std::mutex> lock(state_mutex_);
        slots_.set_offsets(offsets);
    }

    std::vector<std::string> get_names() const override {
        std::lock_guard<std::mutex> lock(state_mutex_);
        return slots_.names();
    }

    void set_names(const std::vector<std::string>& names) override {
        std::lock_guard<std::mutex> lock(state_mutex_);
        slots_.set_names(names);
    }

private:
    // NotConnected while disconnected and once the link is lost (decision
    // 0009 point 3), before the fault check or the Position cache is reached.
    void ensure_connected() const {
        if (!connected_.load()) {
            throw AlpacaException("Filter wheel not connected", AlpacaError::NotConnected);
        }
        if (!protocol_.link_alive()) {
            throw AlpacaException("Filter wheel link lost; Connect again once the wheel is back",
                                  AlpacaError::NotConnected);
        }
    }

    // Driver state first, then the wrapper teardown (joins the reader, clears
    // the cached status, firmware date and loss reason, closes the port if the
    // loss has not already released it). Caller holds transition_mutex_.
    void teardown() {
        connected_.store(false);
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            model_.clear();
            moving_ = false;
            target_slot_ = 0;
        }
        protocol_.disconnect();
    }

    // Issue #237: Position is served from the reader thread's cache, so a
    // dead serial link would otherwise report the last slot forever. While
    // the wrapper has the link latched faulted, Position and moves throw
    // DriverException (Connected is still true, so not NotConnected) until
    // frames resume. Names and offsets are driver-side and keep answering.
    void ensure_link_up() const {
        if (const auto fault = protocol_.link_fault()) {
            // A loss that latched after ensure_connected() passed: the wrapper
            // stores its reason and link_lost_ under one lock, so link_alive()
            // is already false and this is NotConnected (decision 0009 point 3).
            ensure_connected();
            throw AlpacaException("Filter wheel communications compromised: " + *fault, AlpacaError::DriverException);
        }
    }

    // A move that has not arrived within kMoveArrivalTimeout: latch the failure (issue #3469) and drop the wrapper's
    // move silence allowance, as the wheel is idle again. Caller holds state_mutex_ (lock order state_mutex_ ->
    // protocol mutex). Throws the failure.
    [[noreturn]] void fail_move_locked(const FilterWheelStatus& s) const {
        moving_ = false;
        protocol_.end_pending_move();
        move_fault_ = "Filter wheel move to position " + std::to_string(target_slot_ - 1) + " did not arrive within " +
                      std::to_string(kMoveArrivalTimeout.count()) + " s";
        if (s.valid && s.since_move) {
            move_fault_ += ": the wheel still reports position " + std::to_string(s.position - 1);
        } else {
            move_fault_ += ": the wheel has sent no status since the command";
        }
        move_fault_ += " (check the wheel's 12 V power)";
        ALPACA_LOG_WARN("WandererAstro", move_fault_);
        throw AlpacaException(move_fault_, AlpacaError::DriverException);
    }

    int device_number_;
    FilterWheelConnectionConfig config_;
    std::atomic<bool> connected_;
    util::TaskClock& clock_;  // times a move against kMoveArrivalTimeout; tests pass a FakeTaskClock
    WandererFilterWheelProtocolWrapper protocol_;

    mutable std::mutex state_mutex_;
    std::string model_;  // status model token captured at connect ("WSFW368"/"WSFW508")
    // Commanded move target (wire slot, 1-based). Position reports -1 until the
    // position in a frame begun after the command matches, then latches idle. Guarded by state_mutex_;
    // moving_ is mutable so the arrival latch can run in const get_position().
    mutable bool moving_ = false;
    int target_slot_ = 0;
    util::TaskClock::clock::time_point move_started_at_{};  // when the current move was sent, on clock_
    // A move that did not arrive (issue #3469): Position throws it until the next move or a reconnect. Guarded by
    // state_mutex_; mutable so the deadline check in const get_position() can latch it.
    mutable std::string move_fault_;
    util::FilterWheelSlots slots_;  // names and offsets; guarded by state_mutex_

    std::mutex transition_mutex_;  // serializes set_connected() connect/disconnect transitions
};

std::unique_ptr<FilterWheelDriver> create_wandererastro_filterwheel(int device_number, const std::string& serial_port,
                                                                    int baud_rate, util::TaskClock& clock) {
    FilterWheelConnectionConfig config;
    config.serial_port = serial_port;
    config.baud_rate = baud_rate;
    return std::make_unique<WandererFilterWheelDriver>(device_number, std::move(config), clock);
}

std::unique_ptr<FilterWheelDriver> create_wandererastro_filterwheel_by_index(int device_number, int filterwheel_index) {
    // Defer the (blocking) port scan to connect time, which runs on the
    // driver's background connection thread — never at registration.
    FilterWheelConnectionConfig config;
    config.auto_detect_index = filterwheel_index;
    return std::make_unique<WandererFilterWheelDriver>(device_number, std::move(config));
}

std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(FilterWheelDriver& driver) {
    return dynamic_cast<WandererFilterWheelDriver&>(driver).consume_link_lost_at_for_testing();
}

}  // namespace alpacacore::vendor::wandererastro
