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
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/pointing.h>
#include <alpacacore/util/rotator_sync_offset_store.h>
#include <alpacacore/vendor/wandererastro/wandererastro_rotator_driver.h>
#include <alpacacore/vendor/wandererastro/wandererastro_rotator_protocol_wrapper.h>
#include <alpacacore/version.h>

#include <atomic>
#include <cmath>
#include <mutex>
#include <optional>
#include <string>

#include "wandererastro_serial_scan.h"

namespace alpacacore::vendor::wandererastro {

class WandererRotatorDriver : public RotatorDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    WandererRotatorDriver(int device_number, RotatorConnectionConfig config, util::TaskClock& clock,
                          util::ConnectionResolver<RotatorConnectionConfig> resolver = {})
        : AsyncConnectable("WandererAstro"),
          device_number_(device_number),
          config_(std::move(config)),
          resolver_(std::move(resolver)),
          connected_(false),
          protocol_(clock) {
        seams_.connection_spawn.bind_sink(
            [this](util::TestSpawn::Spawn spawn) { set_connection_spawn_for_testing(std::move(spawn)); });
        seams_.monitor_spawn.bind_sink(
            [this](util::TestSpawn::Spawn spawn) { protocol_.set_monitor_spawn_for_testing(std::move(spawn)); });
    }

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
        const RotatorModel* const model = model_.load();
        return model != nullptr ? model->name : "WandererAstro Rotator";
    }

    DeviceType get_device_type() const override { return DeviceType::Rotator; }

    std::string fallback_unique_id() const override {
        return "WANDERERASTRO_ROTATOR_" + std::to_string(device_number_);
    }

    // Decision 0018: the router calls this at the upgrade start only, so the
    // offset saved under the device-number ID moves to the device that held that
    // number then. A client that connected first has read 0 from the stored-ID key,
    // so a connected driver takes the moved offset too. Lock order:
    // transition_mutex_, command_mutex_, state_mutex_.
    void adopt_legacy_state() override {
        std::lock_guard<std::mutex> transition(transition_mutex_);
        std::lock_guard<std::mutex> command(command_mutex_);
        const double offset = util::RotatorSyncOffsetStore::load_or_adopt(get_unique_id(), fallback_unique_id());
        if (connected_.load()) {
            std::lock_guard<std::mutex> lock(state_mutex_);
            sync_offset_ = offset;
        }
    }

    std::string get_description() const override { return scale_model().description; }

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

    // The test seams, for seams_for_testing().
    WandererRotatorSeams& seams() { return seams_; }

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
            // A saved serial entry with no port (#508 item 1) is registered so it stays listed;
            // refuse here, in words an operator can act on, instead of opening "".
            if (!resolver_ && config_.serial_port.empty()) {
                throw AlpacaException(
                    "WandererAstro rotator: portPath is required when connectionType is 'serial' (or use 'auto').",
                    AlpacaError::NotConnected);
            }
            const std::string model = detail::connect_serial(protocol_, config_, resolved_, resolver_);
            model_.store(find_rotator_model(model));
            if (model_.load() == nullptr) {
                ALPACA_LOG_WARN("WandererAstro",
                                "Rotator reports an unlisted model '" + model + "'; connected, motion refused");
            }
            {
                // The Sync offset persists across reconnects and restarts (IRotatorV4).
                // Keyed by the stored ID (decision 0018). The offset saved under
                // the device-number ID is moved by adopt_legacy_state(), never here: a
                // rotator added later on the same number must not inherit it.
                const double saved_offset = util::RotatorSyncOffsetStore::load(get_unique_id());
                const bool saved_mirror = util::RotatorSyncOffsetStore::load(mirror_key()) != 0.0;
                std::lock_guard<std::mutex> lock(state_mutex_);
                sync_offset_ = saved_offset;
                mirrored_ = saved_mirror;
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

    bool get_reverse() const override {
        const RotatorState state = live_state();
        std::lock_guard<std::mutex> lock(state_mutex_);
        return state.reverse != mirrored_;
    }

    // Reverse mirrors the angles in the driver, relative to the unit's own reverse flag, which is never written: how
    // the unit counts after a change of that flag is not known, and the count bounds the cable twist (issue #3912).
    // A unit whose flag an older version or the vendor's app has set reads Reverse true and the same angle as before.
    void set_reverse(bool reverse) override {
        ensure_connected();
        std::lock_guard<std::mutex> command(command_mutex_);
        const bool mirrored = reverse != resting_state("set reverse").reverse;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            if (mirrored == mirrored_) {
                return;
            }
        }
        // Saved like the Sync offset, so a restart keeps it; a change that cannot be stored has failed (decision 0008).
        if (!util::RotatorSyncOffsetStore::save(mirror_key(), mirrored ? 1.0 : 0.0)) {
            throw AlpacaException(
                "WandererAstro rotator: Reverse could not be saved, so it was not applied. "
                "Check that the service can write config/rotator_sync_offsets.json.",
                AlpacaError::DriverException);
        }
        std::lock_guard<std::mutex> lock(state_mutex_);
        mirrored_ = mirrored;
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

    double get_mechanical_position() const override {
        const RotatorState state = live_state();
        std::lock_guard<std::mutex> lock(state_mutex_);
        return mechanical_locked(state);
    }

    double get_position() const override {
        const RotatorState state = live_state();
        std::lock_guard<std::mutex> lock(state_mutex_);
        return normalize_angle(mechanical_locked(state) + sync_offset_);
    }

    // One full step of the worm drive.
    double get_step_size() const override { return 1.0 / scale_model().steps_per_degree; }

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

    // The step scale differs by version (#2204): one whose scale is not known connects, but is not moved.
    void require_known_model() const {
        if (model_.load() == nullptr) {
            throw AlpacaException(
                "This rotator is not a WandererRotator Mini or Lite V2, so its step scale is unknown; motion is "
                "refused",
                AlpacaError::InvalidOperation);
        }
    }

    void move(double position) override {
        // IRotator.Move: relative offset from the current Position.
        validate_angle(position);  // InvalidValue wins over NotConnected (driver-lifecycle.instructions.md)
        ensure_connected();
        require_known_model();
        std::lock_guard<std::mutex> command(command_mutex_);
        const RotatorState state = resting_state("move");
        double target = 0.0;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            target = normalize_angle(mechanical_locked(state) + sync_offset_ + position);
        }
        start_move_to(target);
    }

    void move_absolute(double position) override {
        validate_angle(position);  // InvalidValue wins over NotConnected (driver-lifecycle.instructions.md)
        ensure_connected();
        require_known_model();
        std::lock_guard<std::mutex> command(command_mutex_);
        start_move_to(normalize_angle(position));
    }

    void move_mechanical(double position) override {
        validate_angle(position);  // InvalidValue wins over NotConnected (driver-lifecycle.instructions.md)
        ensure_connected();
        require_known_model();
        std::lock_guard<std::mutex> command(command_mutex_);
        const double mechanical_target = normalize_angle(position);
        double logical_target = 0.0;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            logical_target = normalize_angle(mechanical_target + sync_offset_);
        }
        start_move_locked(mechanical_target, logical_target);
    }

    void sync(double position) override {
        // IRotatorV4 Sync is an explicit driver-side offset between Position and
        // MechanicalPosition — no hardware command is involved (the device-level
        // "set zero" would destroy the mechanical coordinate instead).
        validate_angle(position);  // InvalidValue wins over NotConnected (driver-lifecycle.instructions.md)
        ensure_connected();
        std::lock_guard<std::mutex> command(command_mutex_);
        const RotatorState state = resting_state("sync");
        const double target = normalize_angle(position);
        double new_offset = 0.0;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            new_offset = normalize_angle(target - mechanical_locked(state));
        }
        // IRotatorV4: the offset must persist. A Sync that cannot store it has
        // failed, so it throws and keeps the previous offset (decision 0008).
        if (!util::RotatorSyncOffsetStore::save(get_unique_id(), new_offset)) {
            throw AlpacaException(
                "WandererAstro rotator: Sync could not save the offset, so it was not applied. "
                "Check that the service can write config/rotator_sync_offsets.json.",
                AlpacaError::DriverException);
        }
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

    // The rotator's state for a member that needs the link. NotConnected also when a Disconnect or a lost link has
    // cleared the state since the check: a cleared state reads as an angle of 0.
    RotatorState live_state() const {
        ensure_connected();
        seams_.link_checked();
        RotatorState state = protocol_.get_state();
        if (!state.valid) {
            throw AlpacaException("Rotator not connected", AlpacaError::NotConnected);
        }
        return state;
    }

    // As live_state(), for a command that needs the rotator at rest: while it turns, its angle is an estimate. Caller
    // holds command_mutex_, so no move starts after the check.
    RotatorState resting_state(const char* what) const {
        RotatorState state = live_state();
        if (state.moving) {
            throw AlpacaException(std::string("Cannot ") + what + " while the rotator is moving",
                                  AlpacaError::InvalidOperation);
        }
        return state;
    }

    // MechanicalPosition for the unit's own count. Caller holds state_mutex_.
    double mechanical_locked(const RotatorState& state) const {
        return normalize_angle(mirrored_ ? -state.mechanical_angle : state.mechanical_angle);
    }

    // Turns to a MechanicalPosition and records the matching Position for GET targetposition. The wrapper picks the
    // way round that keeps the cables inside the travel. Caller holds command_mutex_.
    void start_move_locked(double mechanical_target, double logical_target) {
        bool mirrored = false;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            mirrored = mirrored_;
        }
        protocol_.move_to(mirrored ? -mechanical_target : mechanical_target);
        std::lock_guard<std::mutex> lock(state_mutex_);
        target_position_ = logical_target;
        has_target_position_ = true;
    }

    void start_move_to(double logical_target) {
        double offset = 0.0;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            offset = sync_offset_;
        }
        start_move_locked(normalize_angle(logical_target - offset), logical_target);
    }

    // The mirror's entry in RotatorSyncOffsetStore, beside the Sync offset (decision 0008).
    std::string mirror_key() const { return get_unique_id() + util::RotatorSyncOffsetStore::kMirrorSuffix; }

    // The last connected version, or the Mini when that one is unlisted.
    const RotatorModel& scale_model() const {
        const RotatorModel* const model = model_.load();
        return model != nullptr ? *model : kRotatorMini;
    }

    int device_number_;
    WandererRotatorSeams seams_;  // test seams, bound in the constructor; empty in production
    RotatorConnectionConfig config_;
    util::ConnectionResolver<RotatorConnectionConfig> resolver_;
    bool resolved_ = false;
    // Set by each connect and kept after a disconnect; nullptr: a version find_rotator_model() does not know.
    std::atomic<const RotatorModel*> model_{&kRotatorMini};
    std::atomic<bool> connected_;
    WandererRotatorProtocolWrapper protocol_;

    mutable std::mutex state_mutex_;
    double sync_offset_ = 0.0;
    bool mirrored_ = false;  // Reverse, relative to the unit's own flag
    double target_position_ = 0.0;
    bool has_target_position_ = false;

    std::mutex transition_mutex_;  // serializes set_connected() connect/disconnect transitions
    // Serializes Sync, Reverse and the start of a move. A Sync or a Reverse
    // holds it from its check that the rotator is at rest through its save and
    // its in-memory write, so the stored value and the one in use always agree.
    // Taken before the wrapper's locks and state_mutex_; never held by a getter
    // or Halt, so a slow save never stalls one.
    std::mutex command_mutex_;
};

std::unique_ptr<RotatorDriver> create_wandererastro_rotator(int device_number, const std::string& serial_port,
                                                            int baud_rate, util::TaskClock& clock) {
    RotatorConnectionConfig config;
    config.serial_port = serial_port;
    config.baud_rate = baud_rate;
    return std::make_unique<WandererRotatorDriver>(device_number, std::move(config), clock);
}

std::unique_ptr<RotatorDriver> create_wandererastro_rotator_by_index(int device_number, int rotator_index,
                                                                     const catalog::AttachedDeviceRoots& roots) {
    auto resolve = [rotator_index, roots] {
        return detail::select_port<RotatorConnectionConfig>(enumerate_wanderer_rotator_ports(roots), rotator_index,
                                                            "WandererRotator", "Rotator");
    };
    return std::make_unique<WandererRotatorDriver>(device_number, RotatorConnectionConfig{}, util::default_task_clock(),
                                                   std::move(resolve));
}

std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(RotatorDriver& driver) {
    return dynamic_cast<WandererRotatorDriver&>(driver).consume_link_lost_at_for_testing();
}

WandererRotatorSeams& seams_for_testing(RotatorDriver& driver) {
    return dynamic_cast<WandererRotatorDriver&>(driver).seams();
}

}  // namespace alpacacore::vendor::wandererastro
