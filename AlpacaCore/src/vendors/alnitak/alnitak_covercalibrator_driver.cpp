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
#include <alpacacore/util/polled_state.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/alnitak/alnitak_covercalibrator_driver.h>
#include <alpacacore/vendor/alnitak/alnitak_protocol_wrapper.h>
#include <alpacacore/version.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

namespace alpacacore::vendor::alnitak {

namespace {

constexpr const char* kLog = "Alnitak";
constexpr auto kPollPeriod = std::chrono::milliseconds(500);
constexpr int kFaultThreshold = 3;
// The motor may take a moment to report running: until a poll this long after the command finds
// it at rest, an unfinished move reads Moving.
constexpr auto kMoveStartGrace = std::chrono::seconds(3);
// The ArduinoFlatBox cover turns 90 degrees in about 15 s at the speed its sketch sets.
constexpr auto kMoveTimeout = std::chrono::seconds(90);

}  // namespace

class AlnitakCoverCalibratorDriver : public CoverCalibratorDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    AlnitakCoverCalibratorDriver(int device_number, AlnitakConnectionConfig config,
                                 util::ConnectionResolver<AlnitakConnectionConfig> resolver, util::TaskClock& clock)
        : AsyncConnectable(kLog),
          clock_(clock),
          device_number_(device_number),
          config_(std::move(config)),
          resolver_(std::move(resolver)),
          state_(
              clock_, poll_generation_, {kPollPeriod, kFaultThreshold, 2 * kPollPeriod, "Alnitak device"},
              [this] { return probe(); }, [this] { release_lost_link(); }) {
        seams_.connection_spawn.bind_sink(
            [this](util::TestSpawn::Spawn spawn) { set_connection_spawn_for_testing(std::move(spawn)); });
    }

    ~AlnitakCoverCalibratorDriver() override {
        shutdown_connection();  // first: joins the connection task before the members it touches die
        std::lock_guard<std::mutex> transition(transition_mutex_);
        teardown_locked();  // the wrapper's destructor then closes the kept port
    }

    int get_device_number() const override { return device_number_; }

    // Decision 0024 rule 1: the brand and the device type until a >P reply has named the model.
    std::string get_name() const override {
        const AlnitakModel* model = model_.load();
        return model != nullptr ? model->name : "Alnitak CoverCalibrator";
    }

    DeviceType get_device_type() const override { return DeviceType::CoverCalibrator; }

    std::string fallback_unique_id() const override {
        return "ALNITAK_COVERCALIBRATOR_" + std::to_string(device_number_);
    }

    std::string get_description() const override { return "Alnitak protocol flat panel or dust cover over USB serial"; }

    std::string get_driver_info() const override { return "AlpacaCore Alnitak CoverCalibrator Driver"; }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    // The >V digits read at connect; web UI only, never DriverInfo.
    std::optional<std::string> get_device_firmware() const override {
        std::lock_guard<std::mutex> lock(firmware_mutex_);
        if (firmware_.empty()) return std::nullopt;
        return firmware_;
    }

    int get_interface_version() const override { return 2; }

    bool get_connected() const override { return connected_.load() && link_up(); }

    std::string get_link_fault() const override {
        if (auto lost = protocol_.link_fault(); !lost.empty()) return lost;
        if (auto fault = state_.fault(); !fault.empty()) return fault;
        return state_.link_lost() ? "no answer to the state poll" : std::string();
    }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    void set_connected(bool connected) override {
        // A connect can wait seconds for a board to boot: serialise set_connected() against itself (#528).
        std::lock_guard<std::mutex> transition(transition_mutex_);
        const bool live = connected_.load() && link_up();
        // Raw flag for the disconnect, link-aware value for the connect (decision 0009).
        if (!connected && record_disconnect_if_connect_in_flight(connected_.load())) return;
        if (connected && consume_pending_disconnect(live)) return;
        if (connected ? live : !connected_.load()) return;

        // For a connect this clears a lost link, so it starts from a clean driver.
        const bool port_kept = connected_.load() && teardown_locked();
        if (!connected) {
            ALPACA_LOG_INFO(kLog, port_kept ? "Disconnected; the port stays open and reserved so that the board does "
                                              "not restart. Remove the device to release it"
                                            : "Disconnected");
            return;
        }
        // After the teardown joined the poll, so a late on_lost cannot stamp past it (decision 0009 rule 3).
        (void)link_lost_at_.consume();
        connect_locked();
    }

    // --- Calibrator ---

    int get_max_brightness() const override {
        require_light(AlpacaError::PropertyNotImplemented);
        return kAlnitakMaxBrightness;
    }

    int get_brightness() const override {
        require_light(AlpacaError::PropertyNotImplemented);
        const auto reading = served();  // a number cannot say "unknown": a faulted link throws (issue #237)
        return reading.value.light_on ? reading.value.brightness : 0;
    }

    CalibratorState get_calibrator_state() const override {
        ensure_connected();
        if (!model_.load()->has_light) return CalibratorState::NotPresent;
        const auto reading = served_or_unknown();
        if (!reading) return CalibratorState::Unknown;
        return reading->value.light_on ? CalibratorState::Ready : CalibratorState::Off;
    }

    bool get_calibrator_changing() const override {
        ensure_connected();
        // The light is set within its own exchange. A faulted link throws: false would say it has settled
        // (decision 0030).
        if (model_.load()->has_light) (void)served();
        return false;
    }

    void calibrator_on(int brightness) override {
        if (brightness < 0 || brightness > kAlnitakMaxBrightness) {
            throw AlpacaException("Brightness " + std::to_string(brightness) + " out of range [0, " +
                                      std::to_string(kAlnitakMaxBrightness) + "]",
                                  AlpacaError::InvalidValue);
        }
        require_light(AlpacaError::MethodNotImplemented);
        // >L turns the light on at level 0 too, so the device itself reports CalibratorOn(0) as Ready.
        set_light(true, brightness);
    }

    void calibrator_off() override {
        require_light(AlpacaError::MethodNotImplemented);
        set_light(false, 0);
    }

    void set_brightness(int brightness) override { calibrator_on(brightness); }

    // --- Cover ---

    CoverState get_cover_state() const override {
        ensure_connected();
        if (!model_.load()->has_cover) return CoverState::NotPresent;
        const auto reading = served_or_unknown();
        if (!reading) return CoverState::Unknown;  // ASCOM's word for "cannot tell" (issue #237)
        std::lock_guard<std::mutex> lock(mutex_);
        return cover_state_locked(*reading);
    }

    bool get_cover_moving() const override {
        ensure_connected();
        if (!model_.load()->has_cover) return false;
        const auto reading = served();
        std::lock_guard<std::mutex> lock(mutex_);
        const CoverState state = cover_state_locked(reading);
        if (state == CoverState::Error) {
            throw AlpacaException("Alnitak cover move failed: " + cover_failure_.value_or(kTimedOut),
                                  AlpacaError::DriverException);
        }
        return state == CoverState::Moving;
    }

    void open_cover() override { start_cover_move(true); }

    void close_cover() override { start_cover_move(false); }

    // The command list has no stop: the move goes on and stays reported (decision 0030).
    void halt_cover() override {
        ensure_connected();
        throw AlpacaException(model_.load()->has_cover ? "The Alnitak protocol has no command to stop the cover"
                                                       : "This Alnitak device has no cover",
                              AlpacaError::MethodNotImplemented);
    }

    AlnitakCoverCalibratorSeams& seams() { return seams_; }

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return link_lost_at_.consume();
    }

private:
    using Reading = util::StateSnapshot<AlnitakStatus>::Reading;

    static constexpr const char* kTimedOut = "the device reports that the cover did not reach its end";

    // Caller holds transition_mutex_.
    void connect_locked() {
        AlnitakIdentity identity;
        util::connect_resolved(
            config_, resolved_, resolver_,
            [this, &identity](const AlnitakConnectionConfig& config) {
                if (config.serial_port.empty()) {
                    throw AlpacaException("Alnitak flat panel: set portPath, or choose auto-detect with a panel index",
                                          AlpacaError::NotConnected);
                }
                try {
                    identity = protocol_.connect(config);
                } catch (const AlpacaException& e) {
                    // Only a vanished node or a port another device now holds scans again: a scan restarts boards.
                    if (util::serial_endpoint_stale(config.serial_port)) {
                        throw util::StaleEndpoint(e.what(), e.error_code());
                    }
                    throw;
                }
            },
            kLog);
        model_.store(identity.model);
        {
            // The command lock waits for a command the last Disconnect overtook, which still notes its move.
            std::lock_guard<std::mutex> command(command_mutex_);
            std::lock_guard<std::mutex> lock(mutex_);
            cover_target_.reset();
            cover_failure_.reset();
        }
        state_.reset();
        if (!state_.start()) {
            const bool lost = !protocol_.link_alive();
            teardown_locked();
            protocol_.release_port();  // a refused connect keeps no port
            throw AlpacaException(lost ? "Alnitak device link lost during connect"
                                       : "The Alnitak device did not answer the first status poll",
                                  lost ? AlpacaError::NotConnected : AlpacaError::DriverException);
        }
        {
            std::lock_guard<std::mutex> lock(firmware_mutex_);
            firmware_ = identity.firmware;
        }
        connected_.store(true);
        ALPACA_LOG_INFO(kLog, std::string(identity.model->name) + " connected");
        const auto first = state_.read();
        if (identity.opened_port && identity.model->has_cover && first && first->value.cover == AlnitakCover::Closed) {
            ALPACA_LOG_WARN(kLog,
                            "The cover is reported closed, but opening the port may have restarted the board, and "
                            "a restarted ArduinoFlatBox always reports that. If the cover is open, close it by "
                            "hand before you use it: an Open would drive it past its end");
        }
    }

    // Caller holds transition_mutex_. Leaves a healthy port open, and says whether it did.
    bool teardown_locked() {
        connected_.store(false);
        state_.stop_and_join();
        // Before reset() clears the latch: a getter can latch a silent link, and the join can end the poll before its
        // on_lost ran.
        if (!link_up()) release_lost_link();
        state_.reset();
        {
            std::lock_guard<std::mutex> lock(firmware_mutex_);
            firmware_.clear();
        }
        return protocol_.disconnect();
    }

    void release_lost_link() {
        link_lost_at_.note(clock_.now());  // the first detection wins
        protocol_.release_port();
    }

    AlnitakStatus probe() {
        const auto asked_at = clock_.now();
        try {
            const auto status = protocol_.get_status();
            note_settled(status, asked_at);
            return status;
        } catch (...) {
            if (!protocol_.link_alive()) state_.lose_link();
            throw;
        }
    }

    // Waits for the command before it, then lets a Disconnect that came in meanwhile refuse this one.
    std::unique_lock<std::mutex> begin_command() {
        (void)served();
        std::unique_lock<std::mutex> command(command_mutex_);
        seams_.before_send();
        ensure_connected();
        return command;
    }

    void set_light(bool on, int brightness) {
        const auto command = begin_command();
        protocol_.set_light(on, brightness);
        state_.write([on, brightness](AlnitakStatus& s) {
            s.light_on = on;
            if (on) s.brightness = brightness;
        });
    }

    void start_cover_move(bool open) {
        ensure_connected();
        if (!model_.load()->has_cover) {
            throw AlpacaException("This Alnitak device has no cover", AlpacaError::MethodNotImplemented);
        }
        const auto command = begin_command();
        try {
            protocol_.move_cover(open);
        } catch (const UnconfirmedCommand&) {
            note_move(open);  // the cover may be moving; the poll finds out
            throw;
        }
        note_move(open);
    }

    void note_move(bool open) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            cover_target_ = open ? AlnitakCover::Open : AlnitakCover::Closed;
            cover_command_at_ = clock_.now();
            cover_failure_.reset();
        }
        state_.write([](AlnitakStatus& s) { s.motor_running = true; });
    }

    // Ends a move once a poll asked after the command finds the cover still at the wanted end, whether or not a client
    // reads the state: a target kept past the move would claim a later move made outside the driver.
    void note_settled(const AlnitakStatus& s, util::TaskClock::clock::time_point asked_at) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (cover_target_ == s.cover && !s.motor_running && asked_at >= cover_command_at_) cover_target_.reset();
    }

    // Caller holds mutex_. Keeps a failed move until the next command or connect (the ASCOM async FAQ).
    CoverState cover_state_locked(const Reading& reading) const {
        if (cover_failure_) return CoverState::Error;
        const auto& s = reading.value;
        if (!cover_target_) {
            if (s.motor_running) return CoverState::Moving;
            switch (s.cover) {
                case AlnitakCover::Closed:
                    return CoverState::Closed;
                case AlnitakCover::Open:
                    return CoverState::Open;
                case AlnitakCover::TimedOut:
                    return CoverState::Error;
                case AlnitakCover::Neither:
                    break;
            }
            return CoverState::Unknown;  // at rest part-way
        }
        // note_settled() drops the target of a finished move before its frame is served, so this one is not finished.
        const auto elapsed = clock_.now() - cover_command_at_;
        std::string failure;
        if (elapsed > kMoveTimeout) {
            failure = "the cover did not reach its end within " +
                      std::to_string(std::chrono::duration_cast<std::chrono::seconds>(kMoveTimeout).count()) + " s";
        } else if (!s.motor_running && reading.measured_at - cover_command_at_ >= kMoveStartGrace) {
            // The frame's age, not the clock's: an early frame stays served while polls go unanswered.
            failure = s.cover == AlnitakCover::TimedOut ? kTimedOut : "the cover stopped before reaching its end";
        } else {
            return CoverState::Moving;
        }
        ALPACA_LOG_WARN(kLog, "Cover move failed: " + failure);
        cover_failure_ = std::move(failure);
        return CoverState::Error;
    }

    bool link_up() const { return protocol_.link_alive() && !state_.link_lost(); }

    void ensure_connected() const {
        if (!connected_.load()) throw AlpacaException("Alnitak device not connected", AlpacaError::NotConnected);
        if (!link_up()) {
            throw AlpacaException("Alnitak device link lost; Connect again once it is back", AlpacaError::NotConnected);
        }
    }

    // Connection first, then whether the device has the part (issue #1919).
    void require_light(int code) const {
        ensure_connected();
        if (!model_.load()->has_light) throw AlpacaException("This Alnitak device has no light", code);
    }

    // The polled frame; NotConnected while disconnected or lost, DriverException while faulted.
    Reading served() const {
        ensure_connected();
        return state_.served();
    }

    // Empty while the poll is faulted; NotConnected propagates.
    std::optional<Reading> served_or_unknown() const {
        try {
            return served();
        } catch (const AlpacaException& e) {
            if (e.error_code() != AlpacaError::DriverException) throw;
            ensure_connected();  // a fault that became a loss is NotConnected
            return std::nullopt;
        }
    }

    util::TaskClock& clock_;
    int device_number_;
    AlnitakCoverCalibratorSeams seams_;  // empty in production
    AlnitakConnectionConfig config_;
    util::ConnectionResolver<AlnitakConnectionConfig> resolver_;
    bool resolved_ = false;
    std::atomic<bool> connected_{false};
    // Set before connected_ and kept across a disconnect: null only before the first handshake.
    std::atomic<const AlnitakModel*> model_{nullptr};
    AlnitakProtocolWrapper protocol_;
    util::LinkLostStamp link_lost_at_;  // decision 0009 rule 3

    // Lock order: transition_mutex_ -> command_mutex_ (I/O level: a command's exchange and its state commit) ->
    // mutex_ (short state leaf). Getters take mutex_ only.
    std::mutex transition_mutex_;
    std::mutex command_mutex_;
    mutable std::mutex mutex_;
    std::optional<AlnitakCover> cover_target_;  // Open or Closed while a commanded move is not over
    util::TaskClock::clock::time_point cover_command_at_{};
    mutable std::optional<std::string> cover_failure_;  // set by the first read that sees the failure

    mutable std::mutex firmware_mutex_;
    std::string firmware_;

    // Last: the poll body touches everything above, so the module (whose destructor joins) goes first.
    util::OperationGeneration poll_generation_;
    util::PolledState<AlnitakStatus> state_;
};

std::unique_ptr<CoverCalibratorDriver> create_alnitak_covercalibrator(int device_number, const std::string& serial_port,
                                                                      util::TaskClock& clock) {
    AlnitakConnectionConfig config;
    config.serial_port = serial_port;
    return std::make_unique<AlnitakCoverCalibratorDriver>(device_number, std::move(config),
                                                          util::ConnectionResolver<AlnitakConnectionConfig>{}, clock);
}

std::unique_ptr<CoverCalibratorDriver> create_alnitak_covercalibrator_deferred(
    int device_number, util::ConnectionResolver<AlnitakConnectionConfig> resolver, util::TaskClock& clock) {
    if (!resolver) {
        throw AlpacaException("Alnitak flat panel: a connection resolver is required", AlpacaError::InvalidValue);
    }
    return std::make_unique<AlnitakCoverCalibratorDriver>(device_number, AlnitakConnectionConfig{}, std::move(resolver),
                                                          clock);
}

AlnitakConnectionConfig resolve_alnitak_by_index(int panel_index, const catalog::AttachedDeviceRoots& roots) {
    const auto ports = enumerate_alnitak_ports(roots);
    if (ports.empty()) {
        throw AlpacaException(util::serial_auto_detect_failed_message("Alnitak flat panel") +
                                  " Auto-detect looks at genuine Arduino boards only: for another USB adapter, such as "
                                  "the CH340 of a clone, set the serial port",
                              AlpacaError::NotConnected);
    }
    if (panel_index < 0 || static_cast<std::size_t>(panel_index) >= ports.size()) {
        throw AlpacaException("Panel index " + std::to_string(panel_index) + " out of range (detected " +
                                  std::to_string(ports.size()) + ")",
                              AlpacaError::NotConnected);
    }
    AlnitakConnectionConfig config;
    config.serial_port = ports[static_cast<std::size_t>(panel_index)].port_path;
    ALPACA_LOG_INFO(kLog, "Auto-detected a flat panel at " + config.serial_port);
    return config;
}

std::unique_ptr<CoverCalibratorDriver> create_alnitak_covercalibrator_by_index(int device_number, int panel_index) {
    // The scan runs at connect, never here (#659).
    return create_alnitak_covercalibrator_deferred(device_number,
                                                   [panel_index] { return resolve_alnitak_by_index(panel_index); });
}

std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(CoverCalibratorDriver& driver) {
    return dynamic_cast<AlnitakCoverCalibratorDriver&>(driver).consume_link_lost_at_for_testing();
}

AlnitakCoverCalibratorSeams& seams_for_testing(CoverCalibratorDriver& driver) {
    return dynamic_cast<AlnitakCoverCalibratorDriver&>(driver).seams();
}

}  // namespace alpacacore::vendor::alnitak
