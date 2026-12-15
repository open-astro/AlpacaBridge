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
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/ttl_status_cache.h>
#include <alpacacore/vendor/ioptron/ioptron_filterwheel_driver.h>
#include <alpacacore/vendor/ioptron/ioptron_iefw_protocol_wrapper.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace alpacacore::vendor::ioptron {

namespace {

// A commanded move that has not reported its slot by then has failed (issue #3469, the SFW's rig finding): a wheel
// that answers :WP# with another slot, or with -1, for this long is not going to arrive, and Position would otherwise
// read -1 forever. The slowest moves seen are 3.5 s (iEFW-18) and 3.0 s (iEFW-15), ConformU's long moves.
constexpr auto kMoveArrivalTimeout = std::chrono::seconds(30);

}  // namespace

// Shape and semantics follow the ZWO EFW driver (the project's canonical
// filter wheel): names live in config, offsets in memory, both sized to the slot count
// learned at connect, and single-token shorthand ("LRGB") expands per slot.
class IefwFilterWheelDriver : public FilterWheelDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    IefwFilterWheelDriver(int device_number, std::optional<std::string> serial_port, std::optional<int> wheel_index,
                          const std::string& model, util::TaskClock& clock, catalog::AttachedDeviceRoots roots = {})
        : AsyncConnectable("iOptron"),
          clock_(clock),
          device_number_(device_number),
          serial_port_(std::move(serial_port)),
          wheel_index_(wheel_index),
          roots_(std::move(roots)),
          connected_(false),
          protocol_(),
          model_name_(model == "iefw18" ? "iEFW-18" : "iEFW-15"),
          status_cache_(kCacheLabel, kStatusTtl, 3, "iOptron", clock) {}

    ~IefwFilterWheelDriver() override {
        // Blocks new connection tasks, then joins the in-flight one — MUST be
        // first, before members the task touches are destroyed (base contract).
        shutdown_connection();
        if (connected_.load()) {
            try {
                set_connected(false);  // NOLINT(clang-analyzer-optin.cplusplus.VirtualCall): most-derived class
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN("iOptron", "Error during iEFW destruction: " + std::string(e.what()));
            }
        }
    }

    int get_device_number() const override { return device_number_; }

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return link_lost_at_.consume();
    }

    void set_move_check_hook_for_testing(std::function<void()> hook) { move_check_hook_ = std::move(hook); }

    // Name follows the user-selected model (config "model": iefw15 / iefw18),
    // fixed at construction. The slot count comes from the wheel's
    // :DeviceInfo# model code at connect (99 = 5 slots, 98 = 8 slots,
    // confirmed on an iEFW-15); a mismatch with the selected model is logged.
    std::string get_name() const override {
        return unlisted_model_.load() ? "iOptron Filter Wheel" : "iOptron " + model_name_;
    }

    DeviceType get_device_type() const override { return DeviceType::FilterWheel; }

    std::string fallback_unique_id() const override { return "IOPTRON_IEFW_" + std::to_string(device_number_); }

    std::string get_description() const override { return "iOptron iEFW Filter Wheel Driver"; }

    std::string get_driver_info() const override { return "AlpacaCore iOptron iEFW Filter Wheel Driver"; }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    // Firmware captured at connect; surfaced in the web UI only (never
    // DriverInfo). Set at connect and kept until the next Connect or
    // Disconnect; a lost link hides it (the wrapper's lock-free latch), so the
    // web UI never shows firmware beside Connected false.
    std::optional<std::string> get_device_firmware() const override {
        // The node check runs before mutex_, as it may release the port (issue #3481); the latch is re-read under it.
        const bool alive = protocol_.link_alive();
        std::lock_guard<std::mutex> lock(mutex_);
        if (!alive || !protocol_.link_verdict_alive()) {
            stamp_lost_link_locked();  // the node check can find a pull here, with no operation to stamp it
            return std::nullopt;
        }
        if (firmware_.empty()) {
            return std::nullopt;
        }
        return firmware_;
    }

    int get_interface_version() const override { return 3; }

    // Connected follows the serial link (decision 0009 rule 2): once an exchange
    // has seen the port gone, or the wrapper's node check finds the device node
    // gone (issue #3481), the wrapper latches the loss and releases the port.
    // Both reads are lock-free; only a lost link takes mutex_ (in stamp_lost_link()), to stamp the loss.
    bool get_connected() const override {
        if (!connected_.load()) return false;
        if (protocol_.link_alive()) return true;
        stamp_lost_link();
        return false;
    }

    // Decision 0009 rules 1 and 5: the loss reason, kept after the link is lost, else the Position fault latched by
    // the status cache (Connected stays true). Neither read waits on the wire: the wrapper's text mutex and the
    // cache's fault mutex are leaves no exchange holds.
    std::string get_link_fault() const override {
        std::string lost = protocol_.link_fault();
        if (!lost.empty()) {
            return lost;
        }
        return status_cache_.fault();
    }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    void set_connected(bool connected) override {
        // transition_mutex_ spans the whole call and no getter takes it: the connect handshake runs
        // under it and the I/O lock, never under mutex_ (decision 0016).
        std::lock_guard<std::mutex> transition(transition_mutex_);
        // Base gates BEFORE the idempotency check (see AsyncConnectable).
        if (!connected && record_disconnect_if_connect_in_flight(connected_.load())) {
            return;
        }
        if (connected && consume_pending_disconnect(connected_.load())) {
            return;
        }
        // The connect check reads the link-aware value, so Connect over a lost
        // link reconnects (decision 0009 rule 4); the disconnect check reads
        // the raw flag, so a lost link still runs the teardown (#1289).
        if (connected ? connected_.load() && protocol_.link_alive() : !connected_.load()) {
            return;
        }

        if (connected) {
            // Start clean: after a lost link the raw flag and the firmware
            // from before the loss are still set, and Connected must not read
            // true while the reconnect is still reading the wheel.
            teardown_locked();
            (void)link_lost_at_.consume();  // the relink consumes the loss stamp (decision 0009 rule 3)
            {
                std::lock_guard<std::mutex> io(io_mutex_);
                IefwConnectionConfig config;
                config.serial_port = resolve_serial_port();
                IefwDeviceInfo info = protocol_.connect(config);
                try {
                    publish_connect_state(info);
                } catch (...) {
                    protocol_.disconnect();
                    throw;
                }
            }
            // After the I/O lock is released: the cache lock is taken before it, never inside it.
            // Also drops a closed frame that a refill racing the last disconnect cached after that
            // disconnect's reset(): it counts as a good reply and would be served for up to the TTL.
            status_cache_.reset();
            connected_.store(true);
            int slots = 0;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                slots = slots_.slot_count().value_or(0);
            }
            ALPACA_LOG_INFO("iOptron", model_name_ + " filter wheel connected (" + std::to_string(slots) + " slots)");
            return;
        }

        teardown_locked();
        ALPACA_LOG_INFO("iOptron", "iEFW filter wheel disconnected");
    }

    int get_position() const override {
        const LossStamp loss_stamp{*this};
        ensure_connected();
        // The refill runs under the cache's own mutex, then the I/O lock (lock order: cache mutex, I/O lock,
        // mutex_), so it must not take mutex_ and no caller may hold mutex_ or the I/O lock around the cache.
        Status status;
        try {
            status = status_cache_.get([this] {
                std::lock_guard<std::mutex> io(io_mutex_);
                Status fresh;
                if (!connected_.load()) {
                    // A disconnect that won the I/O lock has closed the port. Returning (not throwing) keeps it
                    // out of the link-health count; the disconnect's reset() drops this frame.
                    fresh.closed = true;
                    return fresh;
                }
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    fresh.move_seq = move_seq_;
                }
                fresh.wire = protocol_.get_position();
                return fresh;
            });
        } catch (const std::exception&) {
            // A refill that lost the link counts as a failed read for the cache, which turns the third one in a row
            // into its "communications compromised" DriverException; a lost link is NotConnected (decision 0009
            // rule 3), whatever the count. So is a fault that has now stood past the staleness bound (rule 2).
            ensure_connected();
            {
                std::lock_guard<std::mutex> io(io_mutex_);
                lose_link_if_fault_stale_locked();
            }
            throw;
        }
        if (status.closed) {
            throw AlpacaException("Filter wheel not connected", AlpacaError::NotConnected);
        }
        // :WP# answers -1 while the wheel is moving. Also hold -1 from the
        // moment a move is commanded until the wheel reports the target, so
        // a poll that lands before the motor starts does not show the old
        // slot as "arrived" (IFilterWheel: Position is -1 while moving).
        int result = static_cast<int>(status.wire);
        {
            std::lock_guard<std::mutex> lock(mutex_);
            // A move that failed keeps its error until the next move or a reconnect (the ASCOM async rule).
            if (!move_fault_.empty()) {
                throw AlpacaException(move_fault_, AlpacaError::DriverException);
            }
            const bool arrived = status.wire >= 0 && status.move_seq == move_seq_ && status.wire == target_;
            if (moving_ && !arrived && clock_.now() - move_started_at_ > kMoveArrivalTimeout) {
                fail_move_locked(status.wire);
            }
            if (status.wire < 0) {
                result = -1;
            } else if (moving_) {
                // A frame read before the latest move was commanded cannot show that move's arrival.
                if (status.move_seq != move_seq_ || status.wire != target_) {
                    result = -1;
                } else {
                    moving_ = false;
                }
            }
        }
        if (result < 0) {
            // A moving frame is not held: the next poll goes to the wheel, so the move end is seen at once.
            status_cache_.invalidate();
        }
        return result;
    }

    void set_position(int position) override {
        const LossStamp loss_stamp{*this};
        // Range validation precedes the connection check (ASCOM precedence):
        // a negative position is unconditionally invalid. The upper bound
        // depends on the slot count (known after connect), checked below.
        if (position < 0) {
            throw AlpacaException("Filter position out of range", AlpacaError::InvalidValue);
        }
        {
            ensure_connected();  // the node check, before mutex_ (issue #3481)
            if (move_check_hook_) move_check_hook_();
            std::lock_guard<std::mutex> lock(mutex_);
            // Under mutex_ (issue #2553): a Disconnect clears the slot count and connected_ together under this
            // lock, so a move racing one is NotConnected here, never a missing slot count. The connect publishes the
            // count before it sets connected_, so a connected wheel always has one.
            ensure_connected_locked();
            if (position >= slots_.slot_count().value_or(0)) {
                throw AlpacaException("Filter position out of range", AlpacaError::InvalidValue);
            }
        }
        try {
            // The I/O lock spans the latch set, :WM and the restore, so two concurrent moves cannot
            // interleave (A sets its target, B sets and sends :WM, A sends :WM: the wheel ends on A's
            // slot with B's target latched).
            std::lock_guard<std::mutex> io(io_mutex_);
            // A disconnect that won the I/O lock has closed the port; mutex_ held across the move gave
            // this guarantee before the conversion.
            ensure_connected();
            // Decision 0009 rule 1: a latched Position fault refuses the move, as it refuses the read; a wheel that
            // does not answer :WP# would otherwise take :WM with no ack and report success. Past the staleness
            // bound the refused move loses the link (rule 2). Only a good Position read clears the fault.
            lose_link_if_fault_stale_locked();
            if (const std::string fault = status_cache_.fault(); !fault.empty()) {
                throw AlpacaException(std::string(kCacheLabel) + " communications compromised: " + fault,
                                      AlpacaError::DriverException);
            }
            std::int32_t previous_target = 0;
            bool previous_moving = false;
            util::TaskClock::clock::time_point previous_started_at{};
            std::string previous_fault;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                previous_target = target_;
                previous_moving = moving_;
                previous_started_at = move_started_at_;
                previous_fault = move_fault_;  // a copy: the clear below is what ends the old failure
                target_ = position;
                moving_ = true;
                move_started_at_ = clock_.now();
                move_fault_.clear();
                ++move_seq_;
            }
            try {
                protocol_.move_to(position);
            } catch (...) {
                std::lock_guard<std::mutex> lock(mutex_);
                target_ = previous_target;
                moving_ = previous_moving;
                move_started_at_ = previous_started_at;
                move_fault_ = previous_fault;
                throw;
            }
        } catch (...) {
            // A refused or half-done move leaves the cached frame untrusted.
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

private:
    // Decision 0009 rule 3: an operation that leaves the link lost stamps it, once, on the task clock (first call wins,
    // a client's own Disconnect never stamps). Runs as the operation unwinds, with no driver lock held. The check and
    // the stamp hold mutex_, which teardown_locked() clears connected_ under before the port closes and the relink
    // consumes, so a guard that loses that race never stamps a closed or relinked wheel.
    struct LossStamp {
        const IefwFilterWheelDriver& driver;
        ~LossStamp() { driver.stamp_lost_link(); }
    };

    // stamp_lost_link_locked() under mutex_, a short state lock never held across the connect handshake or an
    // exchange; the caller holds no driver lock and has already run the node check (link_alive()).
    void stamp_lost_link() const {
        std::lock_guard<std::mutex> lock(mutex_);
        stamp_lost_link_locked();
    }

    // Decision 0009 rule 3: stamp a lost link, first call wins. Caller holds mutex_, so a teardown that cleared
    // connected_ is never stamped. Reads only the wrapper's latched verdict, never the node check, which may release
    // the port and so runs before mutex_ (issue #3481): get_connected() and get_device_firmware() run it first, and
    // an operation's ensure_connected() ran it before its LossStamp unwinds.
    void stamp_lost_link_locked() const {
        if (connected_.load() && !protocol_.link_verdict_alive()) {
            link_lost_at_.note(clock_.now());
        }
    }

    // NotConnected while disconnected and once the wrapper has seen the port
    // gone (decision 0009 rule 3); lock-free, and checked before the status
    // cache, so a frame from before the loss is never served. Runs the wrapper's
    // node check (issue #3481), which may release the port: no caller holds mutex_.
    void ensure_connected() const {
        if (!connected_.load()) {
            throw AlpacaException("Filter wheel not connected", AlpacaError::NotConnected);
        }
        if (!protocol_.link_alive()) {
            throw AlpacaException(kLinkLostText, AlpacaError::NotConnected);
        }
    }

    // ensure_connected() under mutex_: the wrapper's latched verdict only. The caller ran ensure_connected() first.
    void ensure_connected_locked() const {
        if (!connected_.load()) {
            throw AlpacaException("Filter wheel not connected", AlpacaError::NotConnected);
        }
        if (!protocol_.link_verdict_alive()) {
            throw AlpacaException(kLinkLostText, AlpacaError::NotConnected);
        }
    }

    // Decision 0009 rule 2: a Position fault that has stood past util::kLinkStalenessBound on the task clock is a
    // lost link, found by the next failed read or refused move (there is no poll). The wrapper releases the port and
    // keeps the reason (rules 3 and 5); then this throws NotConnected. Caller holds io_mutex_ (so no exchange is in
    // flight) and no other driver lock; this reads the cache's leaf fault mutex, then takes the wrapper's mutex.
    // Checked under io_mutex_: a Connect since the failed read reset the cache in its teardown before it reopened
    // the port, so a fresh session is never lost on the old fault.
    void lose_link_if_fault_stale_locked() const {
        // The text first: a stale fault was latched at least the bound ago, so it is already set here (a refill that
        // finished its exchange before this took io_mutex_ can clear it or latch a fresh one, never a stale one).
        const std::string fault = status_cache_.fault();
        if (!status_cache_.fault_stale()) {
            return;
        }
        protocol_.lose_link("iEFW Position fault stood for " + std::to_string(util::kLinkStalenessBound.count()) +
                            " s with no good reply: " + fault);
        ensure_connected();
    }

    // Disconnect body shared by the explicit disconnect and the connect. Caller holds transition_mutex_ and no other
    // driver lock. Driver state first, port close second (driver-lifecycle.instructions.md, issue #387). The wrapper
    // releases the serial claim and clears its loss text. After a lost link the port is already closed.
    void teardown_locked() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            firmware_.clear();
            slots_.clear_slot_count();
            connected_.store(false);
        }
        status_cache_.reset();
        // Serialize with the last exchange before the wrapper releases its SerialLink.
        std::lock_guard<std::mutex> io(io_mutex_);
        protocol_.disconnect();
    }

    // Serial mode uses the configured port; auto mode scans at connect so a
    // wheel plugged in after startup is still found.
    std::string resolve_serial_port() {
        if (serial_port_.has_value() && !serial_port_->empty()) {
            return *serial_port_;
        }
        auto ports = enumerate_iefw_ports(roots_);
        if (ports.empty()) {
            throw AlpacaException(util::serial_auto_detect_failed_message("iOptron iEFW filter wheel"),
                                  AlpacaError::NotConnected);
        }
        const int index = wheel_index_.value_or(0);
        if (index < 0 || index >= static_cast<int>(ports.size())) {
            throw AlpacaException("Filter wheel index " + std::to_string(index) + " out of range (detected " +
                                      std::to_string(ports.size()) + ")",
                                  AlpacaError::InvalidValue);
        }
        const auto& port = ports[static_cast<std::size_t>(index)];
        ALPACA_LOG_INFO("iOptron", "Auto-detected " + iefw_model_name(port.info.model) + " at " + port.port_path);
        return port.port_path;
    }

    // :FW1# gives a 12-character firmware string; fall back to the numeric
    // build from the handshake if the wheel does not answer it.
    std::string read_firmware_string(const IefwDeviceInfo& info) {
        try {
            std::string fw = protocol_.get_firmware();
            if (!fw.empty()) {
                return fw;
            }
        } catch (const std::exception& e) {
            ALPACA_LOG_WARN("iOptron", "iEFW firmware query failed: " + std::string(e.what()));
        }
        return info.firmware > 0 ? std::to_string(info.firmware) : std::string();
    }

    // Caller holds io_mutex_ (the reads are wheel exchanges); the state publishes under mutex_.
    void publish_connect_state(const IefwDeviceInfo& info) {
        // An unlisted wheel reports no slot count, so the configured model gives it (#2204).
        const std::int32_t reported_slots = iefw_slot_count(info.model);
        const std::int32_t slots = reported_slots > 0 ? reported_slots : (model_name_ == "iEFW-18" ? 8 : 5);
        unlisted_model_.store(!is_iefw_model(info.model));
        if (iefw_model_name(info.model) != model_name_) {
            ALPACA_LOG_WARN("iOptron", "Configured model " + model_name_ + " but the wheel reports " +
                                           iefw_model_name(info.model) + " (model code " + std::to_string(info.model) +
                                           "); using its " + std::to_string(slots) + " slots");
        }
        std::string firmware = read_firmware_string(info);
        // Offsets stored on the wheel (set via iOptron's own software)
        // seed FocusOffsets when no client has written any; a client's
        // values override and nothing is written back (Player One
        // convention).
        bool offsets_configured = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            offsets_configured = !slots_.offsets().empty();
        }
        std::vector<int> stored;
        if (!offsets_configured) {
            read_stored_offsets(slots, stored);
        }
        // The two reads above log and carry on when they fail; a cable pulled during them lost the link (the
        // wrapper released the port), so this Connect fails rather than publishing a wheel that is gone.
        if (!protocol_.link_alive()) {
            throw AlpacaException(protocol_.link_fault(), AlpacaError::NotConnected);
        }
        std::lock_guard<std::mutex> lock(mutex_);
        firmware_ = std::move(firmware);
        // A FocusOffsets write that landed during the :WF reads is kept (the check above ran unlocked): the seed only
        // fills an empty field. Seed before the publish, which sizes the field to the slot count.
        slots_.seed_offsets(std::move(stored));
        slots_.publish_slot_count(slots, "iOptron");
        // The move latch from before a loss or a Disconnect ends here, under the I/O lock: a set_position that
        // won the lock before the teardown's connected_ flag was seen can still set it after the teardown, but
        // none can run once the handshake holds the lock. Position is not readable while disconnected.
        moving_ = false;
        move_fault_.clear();  // the one clear on the connect path: Position is NotConnected until here
    }

    // A failed read stops the loop; the remaining slots stay 0. Fills the caller's vector, so no local of this
    // function is left for an exception to clean up.
    void read_stored_offsets(std::int32_t slots, std::vector<int>& offsets) {
        offsets.assign(static_cast<std::size_t>(std::max<std::int32_t>(slots, 0)), 0);
        for (std::int32_t slot = 0; slot < slots; ++slot) {
            try {
                offsets[static_cast<std::size_t>(slot)] = protocol_.get_stored_offset(slot);
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN("iOptron",
                                "iEFW stored offset read failed for slot " + std::to_string(slot) + ": " + e.what());
                break;
            }
        }
    }

    // One refill is one :WP#. `wire` is the raw reply (-1 while moving); the moving_/target_ latch is
    // applied by the reader after the cache, never stored in the frame.
    struct Status {
        std::int32_t wire = 0;
        bool closed = false;
        std::uint64_t move_seq = 0;  // move_seq_ when the refill took the I/O lock; the latch needs a match
    };
    static constexpr std::chrono::milliseconds kStatusTtl{100};
    static constexpr const char* kCacheLabel = "iOptron iEFW";  // the status cache's label, its fault text prefix
    static constexpr const char* kLinkLostText = "Filter wheel link lost; Connect again once the wheel is back";
    // set_iefw_move_check_hook_for_testing(): null outside tests; set only with no move in flight.
    std::function<void()> move_check_hook_;

    util::TaskClock& clock_;
    // Decision 0009 rule 3: when the link was lost, on the task clock; consumed by the next Connect.
    mutable util::LinkLostStamp link_lost_at_;
    int device_number_;
    std::optional<std::string> serial_port_;
    std::optional<int> wheel_index_;
    const catalog::AttachedDeviceRoots roots_;  // where the auto-detect scan looks
    std::atomic<bool> connected_;
    mutable IefwProtocolWrapper protocol_;  // its own mutex serialises one exchange (SDK-wrapper leaf)

    // Lock order: transition_mutex_, then the status cache's mutex, then io_mutex_, then mutex_ (a leaf:
    // never held across a wheel exchange or the connect handshake), then the protocol wrapper's mutex.
    // transition_mutex_ spans set_connected() only and no getter takes it; io_mutex_ serialises the
    // latch set + :WM + restore of a move against a :WP# refill and the connect/close. Nothing calls the
    // cache (reset/invalidate) while holding io_mutex_ or mutex_; fault() takes only the leaf fault_mutex_.
    // A lost link is latched inside an exchange (under io_mutex_ and the wrapper's mutex) and takes only the
    // wrapper's leaf fault-text mutex, never a cache lock; link_alive() never waits (#1723), but its node check
    // try-locks the wrapper's mutex to release the port (#3481), so it runs before mutex_ is taken and
    // link_verdict_alive() (no lock, no port) re-reads the latch under mutex_. A stale fault is lost
    // under io_mutex_ by lose_link_if_fault_stale_locked(), which reads the cache's leaf fault mutex (never the
    // cache mutex) and then takes the wrapper's mutex.
    std::mutex transition_mutex_;
    mutable std::mutex io_mutex_;

    // Everything below is guarded by mutex_.
    mutable std::mutex mutex_;
    std::atomic<bool> unlisted_model_{false};
    const std::string model_name_;  // "iEFW-15" / "iEFW-18" from config; fixed after construction
    std::string firmware_;          // web-UI only; set at connect, cleared by the next Connect/Disconnect
    util::FilterWheelSlots slots_;  // count from the handshake model code, published at connect, cleared at teardown
    // Position reports -1 from a commanded move until the wheel reports the
    // target. moving_ is mutable so the arrival latch can run in const get_position().
    mutable bool moving_ = false;
    std::int32_t target_ = 0;
    std::uint64_t move_seq_ = 0;                            // bumped with each latch set, under io_mutex_ and mutex_
    util::TaskClock::clock::time_point move_started_at_{};  // when the latest move was sent, on clock_
    // A move that did not arrive within kMoveArrivalTimeout (issue #3469): Position throws it until the next move or
    // a reconnect. Mutable so the deadline check in const get_position() can latch it.
    mutable std::string move_fault_;

    // Latch a move that has not arrived within kMoveArrivalTimeout and throw it. Caller holds mutex_. @p wire is
    // the slot the wheel reports (-1 while it says it is moving).
    [[noreturn]] void fail_move_locked(std::int32_t wire) const {
        moving_ = false;
        move_fault_ = "Filter wheel move to position " + std::to_string(target_) + " did not arrive within " +
                      std::to_string(kMoveArrivalTimeout.count()) + " s: the wheel still reports " +
                      (wire >= 0 ? "position " + std::to_string(wire) : std::string("moving")) +
                      " (check the wheel's power and that nothing blocks it)";
        ALPACA_LOG_WARN("iOptron", move_fault_);
        throw AlpacaException(move_fault_, AlpacaError::DriverException);
    }

    mutable util::TtlStatusCache<Status> status_cache_;
};

std::unique_ptr<FilterWheelDriver> create_iefw_filterwheel(int device_number, const std::string& serial_port,
                                                           const std::string& model, util::TaskClock& clock) {
    return std::make_unique<IefwFilterWheelDriver>(device_number, serial_port, std::nullopt, model, clock);
}

std::unique_ptr<FilterWheelDriver> create_iefw_filterwheel_by_index(int device_number, int wheel_index,
                                                                    const std::string& model, util::TaskClock& clock,
                                                                    const catalog::AttachedDeviceRoots& roots) {
    return std::make_unique<IefwFilterWheelDriver>(device_number, std::nullopt, wheel_index, model, clock, roots);
}

std::optional<util::TaskClock::clock::time_point> consume_iefw_link_lost_at_for_testing(FilterWheelDriver& driver) {
    return dynamic_cast<IefwFilterWheelDriver&>(driver).consume_link_lost_at_for_testing();
}

void set_iefw_move_check_hook_for_testing(FilterWheelDriver& driver, std::function<void()> hook) {
    dynamic_cast<IefwFilterWheelDriver&>(driver).set_move_check_hook_for_testing(std::move(hook));
}

}  // namespace alpacacore::vendor::ioptron
