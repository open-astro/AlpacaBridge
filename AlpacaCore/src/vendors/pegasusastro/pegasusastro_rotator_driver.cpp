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
#include <alpacacore/util/async_operation.h>
#include <alpacacore/util/auto_detect.h>
#include <alpacacore/util/connection_resolver.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/pointing.h>
#include <alpacacore/util/polled_state.h>
#include <alpacacore/util/rotator_sync_offset_store.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/pegasusastro/pegasusastro_falcon_protocol_wrapper.h>
#include <alpacacore/vendor/pegasusastro/pegasusastro_rotator_driver.h>
#include <alpacacore/version.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>

namespace alpacacore::vendor::pegasusastro {

namespace {

constexpr const char* kLog = "PegasusAstro";
constexpr auto kStatePollPeriod = std::chrono::milliseconds(250);
constexpr int kFaultThreshold = 3;
// A stopped rotator within this of the angle sent has arrived (INDI TARGET_TOLERANCE).
constexpr double kArrivalToleranceDegrees = 0.05;
// The motor may take a moment to start: until then a rotator at rest off its target still counts as moving (INDI
// MOVE_START_TIMEOUT).
constexpr auto kMoveStartGrace = std::chrono::seconds(5);
// Once the motor has turned, a stop off the target that lasts this long is a move that missed.
constexpr auto kSettle = std::chrono::seconds(2);

double wrap(double degrees) { return util::wrap_degrees(degrees); }

// The unsigned distance between two angles, in [0, 180].
double angle_distance(double a, double b) {
    const double d = wrap(a - b);
    return d > 180.0 ? 360.0 - d : d;
}

// The state the getters serve: one FA report, with the driver's own view of a move under way already in `moving`, so
// IsMoving and Position always come from the same report.
struct Frame {
    double device_deg = 0.0;  // the unit's own angle
    bool device_reversed = false;
    bool moving = false;
};

}  // namespace

class FalconRotatorDriver : public RotatorDriver, protected alpacacore::AsyncConnectable {
public:
    ALPACA_EXPOSE_CONNECT_ERROR()

    FalconRotatorDriver(int device_number, FalconConnectionConfig config,
                        util::ConnectionResolver<FalconConnectionConfig> resolver, util::TaskClock& clock)
        : AsyncConnectable(kLog),
          clock_(clock),
          device_number_(device_number),
          config_(std::move(config)),
          resolver_(std::move(resolver)),
          state_(
              clock_, state_poll_generation_, poll_config(), [this] { return probe(); },
              // A port the wrapper saw gone is already released; its disconnect() would clear the loss reason
              // get_link_fault() keeps until the next Connect or Disconnect (decision 0009 rule 5).
              [this] {
                  link_lost_at_.note(clock_.now());
                  if (protocol_.link_alive()) protocol_.disconnect();
              }) {
        seams_.connection_spawn.bind_sink(
            [this](util::TestSpawn::Spawn spawn) { set_connection_spawn_for_testing(std::move(spawn)); });
    }

    ~FalconRotatorDriver() override {
        // Blocks new connection tasks, then joins the in-flight one: first, before members it touches die.
        shutdown_connection();
        state_.stop_and_join();
        std::lock_guard<std::mutex> transition(transition_mutex_);
        if (connected_.load()) teardown_locked();
    }

    // --- Common Alpaca device interface ---

    int get_device_number() const override { return device_number_; }
    std::string get_name() const override { return "Pegasus Astro Falcon Rotator v2"; }
    DeviceType get_device_type() const override { return DeviceType::Rotator; }
    std::string fallback_unique_id() const override { return "PEGASUSASTRO_ROTATOR_" + std::to_string(device_number_); }
    std::string get_description() const override { return "Pegasus Astro Falcon Rotator v2 (M68)"; }
    std::string get_driver_info() const override { return "AlpacaCore Pegasus Astro Falcon Rotator v2 Driver"; }
    std::string get_driver_version() const override { return alpacacore::kVersion; }
    int get_interface_version() const override { return 4; }

    std::optional<std::string> get_device_firmware() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (firmware_.empty()) return std::nullopt;
        return firmware_;
    }

    bool get_connected() const override { return connected_.load() && link_up(); }

    std::string get_link_fault() const override {
        if (auto lost = protocol_.link_fault(); !lost.empty()) return lost;
        if (auto fault = state_.fault(); !fault.empty()) return fault;
        return state_.link_lost() ? "no answer to the state poll" : std::string();
    }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    void set_connected(bool connected) override {
        // A connect is a multi-second handshake: serialise set_connected() against itself (#528).
        std::lock_guard<std::mutex> transition(transition_mutex_);
        const bool live = connected_.load() && link_up();
        if (!connected && record_disconnect_if_connect_in_flight(connected_.load())) return;
        if (connected && consume_pending_disconnect(live)) return;
        if (connected ? live : !connected_.load()) return;

        if (!connected) {
            teardown_locked();
            ALPACA_LOG_INFO(kLog, "Falcon Rotator v2 disconnected");
            return;
        }
        if (connected_.load()) teardown_locked();  // a lost link: start from a clean driver
        // After the teardown joined the poll, so a late on_lost cannot stamp past it (decision 0009 rule 3).
        (void)link_lost_at_.consume();
        FalconInfo info;
        util::connect_resolved(
            config_, resolved_, resolver_,
            [this, &info](const FalconConnectionConfig& cfg) {
                if (cfg.serial_port.empty()) {
                    throw AlpacaException("Falcon Rotator v2: set portPath, or choose auto-detect with a rotator index",
                                          AlpacaError::NotConnected);
                }
                try {
                    info = protocol_.connect(cfg);
                } catch (const AlpacaException& e) {
                    // Only a vanished node or a port another connected device now holds re-scans.
                    if (util::serial_endpoint_stale(cfg.serial_port)) {
                        throw util::StaleEndpoint(e.what(), e.error_code());
                    }
                    throw;
                }
            },
            kLog);
        if (!info.cable_limit.value_or(true)) {
            ALPACA_LOG_WARN(kLog,
                            "Falcon Rotator v2: the unit's 220 degree cable limit is off, so a move can wind up the "
                            "cables. Turn it on in Pegasus Astro's software.");
        }
        // The Sync offset and Reverse persist across reconnects and restarts (IRotatorV4, decision 0008), keyed by
        // the stored ID (decision 0018). A new driver has no legacy key to adopt.
        const double saved_offset = util::RotatorSyncOffsetStore::load(get_unique_id());
        const bool saved_mirror = util::RotatorSyncOffsetStore::load(mirror_key()) != 0.0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            sync_offset_ = saved_offset;
            mirrored_ = saved_mirror;
        }
        state_.reset();
        if (!state_.start()) {
            const bool lost = !protocol_.link_alive();
            state_.stop_and_join();
            state_.reset();
            protocol_.disconnect();
            throw AlpacaException(lost ? "Falcon Rotator v2 link lost during connect"
                                       : "Falcon Rotator v2 did not answer the first status poll",
                                  lost ? AlpacaError::NotConnected : AlpacaError::DriverException);
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            firmware_ = info.firmware;
        }
        connected_.store(true);
    }

    // --- Rotator ---

    bool get_can_reverse() const override { return true; }

    // Reverse mirrors the angles in the driver, relative to the unit's own direction flag, which is never written: what
    // FN does to the reported angle and to the firmware's cable limit is not documented.
    bool get_reverse() const override {
        const auto reading = served();
        std::lock_guard<std::mutex> lock(mutex_);
        return reading.value.device_reversed != mirrored_;
    }

    void set_reverse(bool reverse) override {
        ensure_connected();
        std::lock_guard<std::mutex> command(command_mutex_);
        const bool mirrored = reverse != served().value.device_reversed;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (mirrored == mirrored_) return;
        }
        if (!util::RotatorSyncOffsetStore::save(mirror_key(), mirrored ? 1.0 : 0.0)) {
            throw AlpacaException(
                "Falcon Rotator v2: Reverse could not be saved, so it was not applied. "
                "Check that the service can write config/rotator_sync_offsets.json.",
                AlpacaError::DriverException);
        }
        std::lock_guard<std::mutex> lock(mutex_);
        mirrored_ = mirrored;
    }

    bool get_is_moving() const override {
        const auto reading = served();
        std::lock_guard<std::mutex> lock(mutex_);
        // The failed-async rule (ascom-contract.instructions.md): kept until the next Move, Halt or reconnect.
        if (!move_failure_.empty()) throw AlpacaException(move_failure_, AlpacaError::DriverException);
        return reading.value.moving;
    }

    double get_mechanical_position() const override {
        const auto reading = served();
        std::lock_guard<std::mutex> lock(mutex_);
        return mechanical_locked(reading.value.device_deg);
    }

    double get_position() const override {
        const auto reading = served();
        std::lock_guard<std::mutex> lock(mutex_);
        return wrap(mechanical_locked(reading.value.device_deg) + sync_offset_);
    }

    double get_step_size() const override {
        ensure_connected();
        return kFalconAngleStepDegrees;
    }

    double get_target_position() const override {
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        return target_position_;
    }

    void set_target_position(double position) override {
        validate_angle(position);  // InvalidValue before NotConnected
        ensure_connected();
        std::lock_guard<std::mutex> lock(mutex_);
        target_position_ = wrap(position);
    }

    void halt() override {
        ensure_connected();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ++motion_generation_;  // a move that still waits is not sent after this stop
        }
        // One lock from the send to the driver state, so a Halt cannot end a move that started after it.
        std::lock_guard<std::mutex> command(command_mutex_);
        protocol_.halt();  // sent even while a fault stands: a stop is never withheld
        {
            // The served frame stays: IsMoving ends with the poll that finds the motor stopped.
            std::lock_guard<std::mutex> lock(mutex_);
            motion_ = Motion{};
            move_failure_.clear();
        }
        (void)served();  // a latched fault fails the call, the stop is sent
    }

    void move(double position) override {
        // IRotator.Move: relative to the current Position, read now and not from a frame up to one poll old.
        validate_angle(position);
        start_move([this, position] {
            const auto status = protocol_.get_status();
            std::lock_guard<std::mutex> lock(mutex_);
            return wrap(mechanical_locked(status.position_deg) + sync_offset_ + position);
        });
    }

    void move_absolute(double position) override {
        validate_angle(position);
        start_move([position] { return wrap(position); });
    }

    void move_mechanical(double position) override {
        validate_angle(position);
        start_move([this, position] {
            std::lock_guard<std::mutex> lock(mutex_);
            return wrap(position + sync_offset_);
        });
    }

    // The offset is the driver's, and the unit's SD is never sent: SD would shift MechanicalPosition, which Sync must
    // leave alone, and its effect on the firmware's cable limit is not documented.
    void sync(double position) override {
        validate_angle(position);
        (void)served();
        std::lock_guard<std::mutex> command(command_mutex_);
        const auto status = protocol_.get_status();
        double offset = 0.0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            offset = wrap(position - mechanical_locked(status.position_deg));
        }
        // A Sync that cannot store its offset has failed: it throws and keeps the previous one (decision 0008).
        if (!util::RotatorSyncOffsetStore::save(get_unique_id(), offset)) {
            throw AlpacaException(
                "Falcon Rotator v2: Sync could not save the offset, so it was not applied. "
                "Check that the service can write config/rotator_sync_offsets.json.",
                AlpacaError::DriverException);
        }
        std::lock_guard<std::mutex> lock(mutex_);
        sync_offset_ = offset;
        target_position_ = wrap(position);
    }

    // The test seams, for seams_for_testing().
    FalconRotatorSeams& seams() { return seams_; }

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return link_lost_at_.consume();
    }

protected:
    std::optional<std::chrono::nanoseconds> device_state_age() const override { return state_.age(); }

private:
    using Reading = util::StateSnapshot<Frame>::Reading;
    using time_point = util::TaskClock::clock::time_point;

    struct Motion {
        bool in_flight = false;      // a move of ours is under way
        double target_device = 0.0;  // the angle sent, in the unit's own frame
        time_point sent_at{};
        bool turned = false;                     // a poll has seen the motor run
        std::optional<time_point> stopped_at{};  // the first poll that found it at rest off the target
    };

    static util::PolledState<Frame>::Config poll_config() {
        return {kStatePollPeriod, kFaultThreshold, 2 * kStatePollPeriod, "Pegasus Astro Falcon Rotator v2"};
    }

    static void validate_angle(double position) {
        if (!std::isfinite(position)) {
            throw AlpacaException("Rotator position is not finite", AlpacaError::InvalidValue);
        }
    }

    std::string mirror_key() const { return get_unique_id() + util::RotatorSyncOffsetStore::kMirrorSuffix; }

    // Between the unit's angle and MechanicalPosition; the same function both ways. Caller holds mutex_. ASCOM angles
    // grow counterclockwise seen from the camera side, the unit's grow clockwise (firmware 2.1 and 2.3), so the
    // plain angle is the mirrored one and Reverse gives the unit's own.
    double mechanical_locked(double degrees) const { return wrap(mirrored_ ? degrees : 360.0 - degrees); }

    // Every move: @p target_position reads what it needs and returns the Position to turn to. The read and the send are
    // one step under command_mutex_, so no Sync, Reverse change or other move falls between.
    void start_move(const std::function<double()>& target_position) {
        std::uint64_t generation = 0;
        std::uint64_t session = 0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            generation = motion_generation_;
            session = session_;
        }
        (void)served();
        seams_.move_before_lock();
        std::lock_guard<std::mutex> command(command_mutex_);
        (void)served();
        const double target = target_position();
        double device_target = 0.0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            device_target = mechanical_locked(target - sync_offset_);
        }
        try {
            protocol_.move_to(device_target, [&] {
                seams_.move_before_send();
                std::lock_guard<std::mutex> lock(mutex_);
                if (motion_generation_ == generation) return;
                if (!connected_.load()) {
                    throw AlpacaException("Falcon Rotator v2 not connected", AlpacaError::NotConnected);
                }
                throw AlpacaException("The move was cancelled by a Halt or a Disconnect before it was sent",
                                      AlpacaError::InvalidOperation);
            });
        } catch (const UnconfirmedCommand&) {
            note_move_sent(session, target, device_target);  // the motor may be turning: the poll finds out
            throw;
        }
        seams_.move_after_send();
        note_move_sent(session, target, device_target);
    }

    // A Disconnect that ran since the send has ended @p session: the next session does not judge this move.
    void note_move_sent(std::uint64_t session, double target, double device_target) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (session != session_) return;
        motion_ = Motion{};
        motion_.in_flight = true;
        motion_.target_device = device_target;
        motion_.sent_at = clock_.now();
        move_failure_.clear();
        target_position_ = target;
        // Under mutex_, so a poll that judged the previous move cannot publish over it.
        state_.write([](Frame& f) { f.moving = true; });
    }

    // Judges the move under way by one report and says whether the rotator reads as moving. A report asked before the
    // move was sent says nothing about it. One asked at the same instant counts (a frozen task clock): a poll that
    // began before the command never publishes, because the command's state write drops it (decision 0010 point 4).
    bool judge_motion(const FalconStatus& status, time_point asked_at) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!motion_.in_flight || asked_at < motion_.sent_at) return status.running || motion_.in_flight;
        if (status.running) {
            motion_.turned = true;
            motion_.stopped_at.reset();
            return true;
        }
        const double off = angle_distance(status.position_deg, motion_.target_device);
        if (off <= kArrivalToleranceDegrees) {
            motion_ = Motion{};
            return false;
        }
        if (!motion_.stopped_at) motion_.stopped_at = asked_at;
        const bool waiting =
            motion_.turned ? asked_at - *motion_.stopped_at < kSettle : asked_at - motion_.sent_at < kMoveStartGrace;
        if (waiting) return true;
        move_failure_ = std::string("Falcon Rotator v2 ") +
                        (motion_.turned ? "stopped " + std::to_string(off) + " degrees from"
                                        : std::string("did not start its move to")) +
                        " the angle it was sent to (" + format_falcon_angle(motion_.target_device) +
                        " in its own frame)";
        motion_ = Motion{};
        ALPACA_LOG_WARN(kLog, move_failure_);
        return false;
    }

    Frame probe() {
        const auto asked_at = clock_.now();
        try {
            const FalconStatus status = protocol_.get_status();
            Frame frame;
            frame.device_deg = status.position_deg;
            frame.device_reversed = status.reversed;
            frame.moving = judge_motion(status, asked_at);
            return frame;
        } catch (...) {
            if (!protocol_.link_alive()) state_.lose_link();
            throw;
        }
    }

    void teardown_locked() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            connected_.store(false);
            ++motion_generation_;  // a move from this session is never sent in the next one
            ++session_;
            firmware_.clear();
        }
        state_.stop_and_join();
        state_.reset();
        protocol_.disconnect();
        std::lock_guard<std::mutex> lock(mutex_);
        motion_ = Motion{};
        move_failure_.clear();
        target_position_ = 0.0;
    }

    bool link_up() const { return protocol_.link_alive() && !state_.link_lost(); }

    void ensure_connected() const {
        if (!connected_.load()) {
            throw AlpacaException("Falcon Rotator v2 not connected", AlpacaError::NotConnected);
        }
        if (!link_up()) {
            throw AlpacaException("Falcon Rotator v2 link lost; Connect again once the rotator is back",
                                  AlpacaError::NotConnected);
        }
    }

    // The polled frame; NotConnected while disconnected or lost, DriverException while faulted.
    Reading served() const {
        ensure_connected();
        return state_.served();
    }

    util::TaskClock& clock_;
    const int device_number_;
    FalconRotatorSeams seams_;  // test seams; empty in production
    FalconConnectionConfig config_;
    util::ConnectionResolver<FalconConnectionConfig> resolver_;
    bool resolved_ = false;
    std::atomic<bool> connected_{false};
    FalconProtocolWrapper protocol_;
    util::LinkLostStamp link_lost_at_;  // decision 0009 rule 3; consumed by the next Connect

    // Lock order: transition_mutex_ -> command_mutex_ (an I/O-level lock: a command's exchange and its state commit) ->
    // the wrapper's wire lock -> mutex_ (short state leaf) -> the poll module's leaves. Getters take mutex_ only.
    std::mutex transition_mutex_;
    std::mutex command_mutex_;
    mutable std::mutex mutex_;
    std::uint64_t motion_generation_ = 0;  // a Halt or a teardown cancels every move not sent yet
    std::uint64_t session_ = 0;            // a teardown ends it; a move is recorded only in the session that sent it
    Motion motion_;
    std::string move_failure_;  // the last move ended off its target; empty when none
    double target_position_ = 0.0;
    bool mirrored_ = false;     // Reverse, relative to the unit's own flag; persisted by RotatorSyncOffsetStore
    double sync_offset_ = 0.0;  // Position - MechanicalPosition; persisted by RotatorSyncOffsetStore
    std::string firmware_;

    // Declared last: the poll body touches everything above, so the module (whose destructor joins) goes first.
    util::OperationGeneration state_poll_generation_;
    util::PolledState<Frame> state_;
};

std::unique_ptr<RotatorDriver> create_pegasusastro_rotator(int device_number, const std::string& serial_port,
                                                           util::TaskClock& clock) {
    FalconConnectionConfig config;
    config.serial_port = serial_port;
    return std::make_unique<FalconRotatorDriver>(device_number, std::move(config),
                                                 util::ConnectionResolver<FalconConnectionConfig>{}, clock);
}

std::unique_ptr<RotatorDriver> create_pegasusastro_rotator_deferred(
    int device_number, util::ConnectionResolver<FalconConnectionConfig> resolver, util::TaskClock& clock) {
    if (!resolver) {
        throw AlpacaException("Falcon Rotator v2: a connection resolver is required", AlpacaError::InvalidValue);
    }
    return std::make_unique<FalconRotatorDriver>(device_number, FalconConnectionConfig{}, std::move(resolver), clock);
}

std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(RotatorDriver& driver) {
    return dynamic_cast<FalconRotatorDriver&>(driver).consume_link_lost_at_for_testing();
}

FalconRotatorSeams& seams_for_testing(RotatorDriver& driver) {
    return dynamic_cast<FalconRotatorDriver&>(driver).seams();
}

FalconConnectionConfig resolve_falcon_by_index(int rotator_index) {
    const auto ports = enumerate_falcon_ports();
    if (ports.empty()) {
        throw AlpacaException(util::serial_auto_detect_failed_message("Pegasus Astro Falcon Rotator v2"),
                              AlpacaError::NotConnected);
    }
    if (rotator_index < 0 || rotator_index >= static_cast<int>(ports.size())) {
        throw AlpacaException("Rotator index " + std::to_string(rotator_index) + " out of range (detected " +
                                  std::to_string(ports.size()) + ")",
                              AlpacaError::NotConnected);
    }
    FalconConnectionConfig config;
    config.serial_port = ports[static_cast<std::size_t>(rotator_index)].port_path;
    config.auto_detect_index = rotator_index;
    ALPACA_LOG_INFO(kLog, "Auto-detected Falcon Rotator v2 at " + config.serial_port);
    return config;
}

std::unique_ptr<RotatorDriver> create_pegasusastro_rotator_by_index(int device_number, int rotator_index) {
    // The scan runs at connect, never here (serial-autodetect rules, #659).
    return create_pegasusastro_rotator_deferred(device_number,
                                                [rotator_index] { return resolve_falcon_by_index(rotator_index); });
}

}  // namespace alpacacore::vendor::pegasusastro
