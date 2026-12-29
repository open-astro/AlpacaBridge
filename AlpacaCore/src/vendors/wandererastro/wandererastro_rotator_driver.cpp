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
#include <alpacacore/util/logging.h>
#include <alpacacore/util/pointing.h>
#include <alpacacore/util/rotator_sync_offset_store.h>
#include <alpacacore/vendor/wandererastro/wandererastro_rotator_driver.h>
#include <alpacacore/vendor/wandererastro/wandererastro_rotator_protocol_wrapper.h>
#include <alpacacore/version.h>

#include <atomic>
#include <cmath>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

namespace alpacacore::vendor::wandererastro {

class WandererRotatorDriver : public RotatorDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    WandererRotatorDriver(int device_number, RotatorConnectionConfig config,
                          util::TaskClock& clock = util::default_task_clock())
        : AsyncConnectable("WandererAstro"),
          device_number_(device_number),
          config_(std::move(config)),
          connected_(false),
          protocol_(clock) {}

    ~WandererRotatorDriver() override {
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
        return unlisted_model_.load() ? "WandererAstro Rotator" : "WandererAstro WandererRotator Mini";
    }

    DeviceType get_device_type() const override { return DeviceType::Rotator; }

    std::string fallback_unique_id() const override {
        return "WANDERERASTRO_ROTATOR_" + std::to_string(device_number_);
    }

    // Decision 0018: the router calls this at the upgrade start only, so the
    // offset saved under the device-number ID moves to the device that held that
    // number then. A client that connected first has read 0 from the stored-ID key,
    // so a connected driver takes the moved offset too. Lock order:
    // transition_mutex_, sync_mutex_, state_mutex_.
    void adopt_legacy_state() override {
        std::lock_guard<std::mutex> transition(transition_mutex_);
        std::lock_guard<std::mutex> serial(sync_mutex_);
        const double offset = util::RotatorSyncOffsetStore::load_or_adopt(get_unique_id(), fallback_unique_id());
        if (connected_.load()) {
            std::lock_guard<std::mutex> lock(state_mutex_);
            sync_offset_ = normalize_angle(offset + unsaved_reset_);
        }
    }

    std::string get_description() const override { return "WandererAstro WandererRotator Mini Rotator Driver"; }

    std::string get_driver_info() const override { return "AlpacaCore WandererAstro Rotator Driver"; }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    // Firmware date (YYYY-MM-DD), captured by the protocol wrapper from the
    // handshake and cleared there on disconnect. Web UI only, never DriverInfo.
    std::optional<std::string> get_device_firmware() const override { return protocol_.get_firmware_date(); }

    // IRotatorV4 (ASCOM Platform 7): MechanicalPosition, MoveMechanical, Sync,
    // Connecting and DeviceState, all of which this driver implements.
    int get_interface_version() const override { return 4; }

    // Connected follows the serial link (decision 0009, issue #1989): once a
    // command write or the move monitor has met a hangup, or the device node
    // is gone (issue #3481), the wrapper has latched the loss. Neither read
    // waits on device I/O.
    bool get_connected() const override { return connected_.load() && protocol_.link_alive(); }

    // Decision 0009 point 5: the loss reason, kept after the link is lost
    // until the next Connect or Disconnect; empty on a healthy link.
    std::string get_link_fault() const override { return protocol_.link_fault(); }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return protocol_.consume_link_lost_at();
    }

    void set_link_checked_hook_for_testing(std::function<void()> hook) { link_checked_hook_ = std::move(hook); }

    void set_connected(bool connected) override {
        // Serialize the whole connect/disconnect transition (see the cover
        // driver for the race this prevents).
        std::lock_guard<std::mutex> transition(transition_mutex_);
        const bool live = get_connected();
        // Base gates BEFORE the idempotency check: a sync disconnect during an
        // in-flight connect looks idempotent (both sides see disconnected) and
        // would be silently dropped without the record; a connect must honor a
        // newer pending disconnect by staying down. The disconnect gate reads
        // the raw flag, so a lost link still runs the teardown; the connect
        // gate reads the link-aware value, so Connect over a lost link
        // reconnects (decision 0009 point 4).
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
                teardown();  // a lost link: join the monitor and drop it before reconnecting
            }
            // Resolve an auto-detect request here (on the background connection
            // thread), not at registration: enumerate the ports and pick the
            // requested match. A local copy keeps config_ as the durable intent
            // so a later reconnect re-scans (robust to the device moving ports).
            RotatorConnectionConfig effective = config_;
            if (effective.serial_port.empty() && effective.auto_detect_index >= 0) {
                auto ports =
                    enumerate_wanderer_rotator_ports(static_cast<std::size_t>(effective.auto_detect_index) + 1);
                if (ports.empty()) {
                    throw AlpacaException(util::serial_auto_detect_failed_message("WandererRotator"),
                                          AlpacaError::NotConnected);
                }
                if (effective.auto_detect_index >= static_cast<int>(ports.size())) {
                    throw AlpacaException("Rotator index " + std::to_string(effective.auto_detect_index) +
                                              " out of range (detected " + std::to_string(ports.size()) + ")",
                                          AlpacaError::NotConnected);
                }
                const auto& port = ports[static_cast<std::size_t>(effective.auto_detect_index)];
                ALPACA_LOG_INFO("WandererAstro", "Auto-detected " + port.model + " at " + port.port_path);
                effective.serial_port = port.port_path;
            }
            // A saved serial entry with no port (#508 item 1) is registered so it stays listed;
            // refuse here, in words an operator can act on, instead of opening "".
            if (effective.serial_port.empty()) {
                throw AlpacaException(
                    "WandererAstro rotator: portPath is required when connectionType is 'serial' (or use 'auto').",
                    AlpacaError::NotConnected);
            }
            const std::string model = protocol_.connect(effective);
            unlisted_model_.store(model.rfind("WandererRotatorMini", 0) != 0);
            if (unlisted_model_.load()) {
                ALPACA_LOG_WARN("WandererAstro",
                                "Rotator reports an unlisted model '" + model + "'; connected, motion refused");
            }
            {
                // The Sync offset persists across reconnects and restarts (IRotatorV4).
                // Keyed by the stored ID (decision 0018). The offset saved under
                // the device-number ID is moved by adopt_legacy_state(), never here: a
                // rotator added later on the same number must not inherit it.
                std::lock_guard<std::mutex> serial(sync_mutex_);
                double offset = util::RotatorSyncOffsetStore::load(get_unique_id());
                // The unit's count was reset to zero in this connect, and the offset is measured from it: take the
                // dropped angle into the offset, so Position still names the angle the camera is at (issue #3912).
                unsaved_reset_ += protocol_.consume_reset_angle().value_or(0.0);
                if (unsaved_reset_ != 0.0) {
                    offset = normalize_angle(offset + unsaved_reset_);
                    if (util::RotatorSyncOffsetStore::save(get_unique_id(), offset)) {
                        unsaved_reset_ = 0.0;
                    } else {
                        // A Connect never fails on storage (decision 0008): Position is right, and the next Connect
                        // or Sync tries the save again.
                        ALPACA_LOG_WARN("WandererAstro",
                                        "Rotator Sync offset could not be saved after the angle reset; Position is "
                                        "wrong after a service restart until the next Sync. Check that the service can "
                                        "write config/rotator_sync_offsets.json");
                    }
                }
                std::lock_guard<std::mutex> lock(state_mutex_);
                sync_offset_ = offset;
                target_position_ = 0.0;
                has_target_position_ = false;
            }
            connected_.store(true);
            ALPACA_LOG_INFO("WandererAstro", "Rotator connected");
        } else {
            teardown();
            ALPACA_LOG_INFO("WandererAstro", "Rotator disconnected");
        }
    }

    // --- Rotator interface ---

    bool get_can_reverse() const override { return true; }

    bool get_reverse() const override { return live_state().reverse; }

    void set_reverse(bool reverse) override {
        ensure_connected();
        protocol_.set_reverse(reverse);
    }

    bool get_is_moving() const override {
        const RotatorState state = live_state();
        if (!state.move_fault.empty()) {
            throw AlpacaException(state.move_fault, AlpacaError::DriverException);
        }
        if (state.completion_missing) {
            // The move ended with no completion report; Position is the move
            // start, so neither "moving" nor "arrived" is true. Say so.
            throw AlpacaException(
                "WandererRotator sent no move completion report; check the DC power supply. Position is the "
                "last confirmed angle until the next move, Halt, Sync or reconnect",
                AlpacaError::DriverException);
        }
        return state.moving;
    }

    double get_mechanical_position() const override { return normalize_angle(live_state().mechanical_angle); }

    double get_position() const override {
        const double mechanical = live_state().mechanical_angle;
        std::lock_guard<std::mutex> lock(state_mutex_);
        return normalize_angle(mechanical + sync_offset_);
    }

    // One full step of the 1142 steps/degree worm drive.
    double get_step_size() const override { return 1.0 / kRotatorMiniStepsPerDegree; }

    double get_target_position() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(state_mutex_);
        return has_target_position_ ? target_position_ : 0.0;
    }

    void set_target_position(double position) override {
        validate_angle(position);  // InvalidValue wins over NotConnected (driver-lifecycle.instructions.md)
        ensure_connected();
        std::lock_guard<std::mutex> lock(state_mutex_);
        target_position_ = normalize_angle(position);
        has_target_position_ = true;
    }

    void halt() override {
        ensure_connected();
        protocol_.halt();
    }

    // The step scale is the Mini's and a Lite differs (#2204): another version connects, but is not moved with it.
    void require_known_model() const {
        if (unlisted_model_.load()) {
            throw AlpacaException(
                "This rotator is not a WandererRotator Mini, so its step scale is unverified; motion is refused",
                AlpacaError::InvalidOperation);
        }
    }

    void move(double position) override {
        // IRotator.Move: relative offset from the current Position.
        validate_angle(position);  // InvalidValue wins over NotConnected (driver-lifecycle.instructions.md)
        ensure_connected();
        require_known_model();
        const double current = get_position();
        start_move_to(normalize_angle(current + position));
    }

    void move_absolute(double position) override {
        validate_angle(position);  // InvalidValue wins over NotConnected (driver-lifecycle.instructions.md)
        ensure_connected();
        require_known_model();
        start_move_to(normalize_angle(position));
    }

    void move_mechanical(double position) override {
        validate_angle(position);  // InvalidValue wins over NotConnected (driver-lifecycle.instructions.md)
        ensure_connected();
        require_known_model();
        const double mechanical_target = normalize_angle(position);
        const double mechanical_current = live_state().mechanical_angle;
        protocol_.move_relative(shortest_delta(mechanical_current, mechanical_target));
        std::lock_guard<std::mutex> lock(state_mutex_);
        target_position_ = normalize_angle(mechanical_target + sync_offset_);
        has_target_position_ = true;
    }

    void sync(double position) override {
        // IRotatorV4 Sync is an explicit driver-side offset between Position and
        // MechanicalPosition — no hardware command is involved (the device-level
        // "set zero" would destroy the mechanical coordinate instead).
        validate_angle(position);  // InvalidValue wins over NotConnected (driver-lifecycle.instructions.md)
        const double mechanical = live_state().mechanical_angle;
        const double target = normalize_angle(position);
        const double new_offset = normalize_angle(target - mechanical);
        std::lock_guard<std::mutex> serial(sync_mutex_);
        // IRotatorV4: the offset must persist. A Sync that cannot store it has
        // failed, so it throws and keeps the previous offset (decision 0008).
        if (!util::RotatorSyncOffsetStore::save(get_unique_id(), new_offset)) {
            throw AlpacaException(
                "WandererAstro rotator: Sync could not save the offset, so it was not applied. "
                "Check that the service can write config/rotator_sync_offsets.json.",
                AlpacaError::DriverException);
        }
        unsaved_reset_ = 0.0;  // the stored offset is measured from the unit's present zero again
        protocol_.clear_completion_missing();
        std::lock_guard<std::mutex> lock(state_mutex_);
        sync_offset_ = new_offset;
        target_position_ = target;
        has_target_position_ = true;
    }

private:
    // NotConnected while disconnected and once the link is lost (decision
    // 0009 point 3, issue #1989).
    void ensure_connected() const {
        if (!connected_.load()) {
            throw AlpacaException("Rotator not connected", AlpacaError::NotConnected);
        }
        if (!protocol_.link_alive()) {
            throw AlpacaException("WandererRotator link lost; Connect again once the rotator is back",
                                  AlpacaError::NotConnected);
        }
    }

    // The rotator's state for a member that reads or uses the angle. NotConnected also when a Disconnect or a lost link
    // has cleared the state since the check: a cleared state reads as an angle of 0, and a Sync would save it (#3912).
    RotatorState live_state() const {
        ensure_connected();
        if (link_checked_hook_) link_checked_hook_();
        RotatorState state = protocol_.get_state();
        if (!state.valid) {
            throw AlpacaException("Rotator not connected", AlpacaError::NotConnected);
        }
        return state;
    }

    // Driver state first, then the wrapper teardown (joins the move monitor,
    // clears the cached state, firmware date and loss reason, closes the port
    // if the loss has not already released it). Caller holds transition_mutex_.
    void teardown() {
        connected_.store(false);
        protocol_.disconnect();
    }

    static void validate_angle(double position) {
        if (!std::isfinite(position)) {
            throw AlpacaException("Rotator position is not finite", AlpacaError::InvalidValue);
        }
    }

    static double normalize_angle(double angle) { return util::wrap_degrees(angle); }

    // Signed shortest rotation from one normalized angle to another, in
    // (-180, 180] degrees — keeps every commanded sweep at most half a turn.
    static double shortest_delta(double from, double to) {
        double delta = std::fmod(to - from, 360.0);
        if (delta > 180.0) {
            delta -= 360.0;
        } else if (delta <= -180.0) {
            delta += 360.0;
        }
        return delta;
    }

    // Issue the relative move that takes Position to logical_target and record
    // the target for GET targetposition.
    void start_move_to(double logical_target) {
        const double current = get_position();
        protocol_.move_relative(shortest_delta(current, logical_target));
        std::lock_guard<std::mutex> lock(state_mutex_);
        target_position_ = logical_target;
        has_target_position_ = true;
    }

    int device_number_;
    RotatorConnectionConfig config_;
    std::atomic<bool> unlisted_model_{false};
    std::atomic<bool> connected_;
    WandererRotatorProtocolWrapper protocol_;
    std::function<void()> link_checked_hook_;  // test seam; empty in production

    mutable std::mutex state_mutex_;
    double sync_offset_ = 0.0;
    double target_position_ = 0.0;
    bool has_target_position_ = false;

    std::mutex transition_mutex_;  // serializes set_connected() connect/disconnect transitions
    // Serializes sync() from its save through its in-memory write, and a
    // Connect's load, reset correction and publish, so the stored offset and
    // sync_offset_ always come from the same one. Taken before state_mutex_;
    // never held by a getter, so a slow save never stalls one.
    std::mutex sync_mutex_;
    // Degrees a Connect's reset dropped from the unit's count that the stored offset does not hold yet, because the
    // save failed. Guarded by sync_mutex_.
    double unsaved_reset_ = 0.0;
};

std::unique_ptr<RotatorDriver> create_wandererastro_rotator(int device_number, const std::string& serial_port,
                                                            int baud_rate, util::TaskClock& clock) {
    RotatorConnectionConfig config;
    config.serial_port = serial_port;
    config.baud_rate = baud_rate;
    return std::make_unique<WandererRotatorDriver>(device_number, std::move(config), clock);
}

std::unique_ptr<RotatorDriver> create_wandererastro_rotator_by_index(int device_number, int rotator_index) {
    // Defer the (blocking) port scan to connect time, which runs on the driver's
    // background connection thread — never on the HTTP registration thread.
    RotatorConnectionConfig config;
    config.auto_detect_index = rotator_index;
    return std::make_unique<WandererRotatorDriver>(device_number, std::move(config));
}

std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(RotatorDriver& driver) {
    return dynamic_cast<WandererRotatorDriver&>(driver).consume_link_lost_at_for_testing();
}

void set_link_checked_hook_for_testing(RotatorDriver& driver, std::function<void()> hook) {
    dynamic_cast<WandererRotatorDriver&>(driver).set_link_checked_hook_for_testing(std::move(hook));
}

}  // namespace alpacacore::vendor::wandererastro
