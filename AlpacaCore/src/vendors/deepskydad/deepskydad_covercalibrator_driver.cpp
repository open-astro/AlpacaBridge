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
#include <alpacacore/vendor/deepskydad/deepskydad_covercalibrator_driver.h>
#include <alpacacore/vendor/deepskydad/deepskydad_flatpanel_protocol_wrapper.h>
#include <alpacacore/version.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace alpacacore::vendor::deepskydad {

namespace {

// Four exchanges per poll ([GMOV] [GLON] [GOPS] [GLBR]); 500 ms keeps the panel's
// MCU mostly idle and still shows a flap move within a second.
constexpr auto kStatePollPeriod = std::chrono::milliseconds(500);
constexpr int kFaultThreshold = 3;
// After [SMOV] the motor may take a moment to report running: until a poll measured
// this long after the command says otherwise, an unfinished move reads Moving.
constexpr auto kMoveStartGrace = std::chrono::seconds(3);
// A flap move that has not reached its end by then is a failed move.
// An FP2 flap travels in 11 s each way (ConformU run, 2026-12-03); INDI sets no bound.
constexpr auto kMoveTimeout = std::chrono::seconds(90);

}  // namespace

class DeepSkyDadCoverCalibratorDriver : public CoverCalibratorDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    DeepSkyDadCoverCalibratorDriver(int device_number, FlatPanelConnectionConfig config,
                                    util::ConnectionResolver<FlatPanelConnectionConfig> resolver = {},
                                    util::TaskClock& clock = util::default_task_clock())
        : AsyncConnectable("DeepSkyDad"),
          clock_(clock),
          device_number_(device_number),
          config_(std::move(config)),
          resolver_(std::move(resolver)),
          state_(
              clock_, state_poll_generation_, poll_config(), [this] { return probe(); },
              // A port the wrapper saw gone is already released; its disconnect() would clear the
              // loss reason get_link_fault() keeps until the next Connect or Disconnect (decision 0009 rule 5).
              [this] {
                  // Every loss ends here, once: a command that saw the port gone is found by the next poll.
                  link_lost_at_.note(clock_.now());
                  if (protocol_.link_alive()) protocol_.disconnect();
              }) {
        seams_.connection_spawn.bind_sink(
            [this](util::TestSpawn::Spawn spawn) { set_connection_spawn_for_testing(std::move(spawn)); });
    }

    ~DeepSkyDadCoverCalibratorDriver() override {
        // Blocks new connection tasks, then joins the in-flight one: first, before members it touches die.
        shutdown_connection();
        state_.stop_and_join();
        // The teardown throws nothing (it stops the poll, clears state and closes the port), so no
        // exception can leave the destructor.
        std::lock_guard<std::mutex> transition(transition_mutex_);
        if (connected_.load()) teardown_locked();
    }

    // --- Common Alpaca device interface ---

    int get_device_number() const override { return device_number_; }

    // Decision 0024 rule 1: the brand and the product family until a [GFRM] reply has named the model.
    std::string get_name() const override {
        if (!model_known_.load()) return "Deep Sky Dad Flat Panel";
        return protocol_.model() == FlatPanelModel::FP1 ? "Deep Sky Dad FP1" : "Deep Sky Dad FP2";
    }

    DeviceType get_device_type() const override { return DeviceType::CoverCalibrator; }

    std::string fallback_unique_id() const override {
        return "DEEPSKYDAD_COVERCALIBRATOR_" + std::to_string(device_number_);
    }

    std::string get_description() const override { return "Deep Sky Dad flat panel (motorized flap and LED panel)"; }

    std::string get_driver_info() const override { return "AlpacaCore Deep Sky Dad CoverCalibrator Driver"; }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    // The [GFRM] banner captured at connect; web UI only, never DriverInfo.
    std::optional<std::string> get_device_firmware() const override {
        std::lock_guard<std::mutex> lock(firmware_mutex_);
        if (firmware_.empty()) return std::nullopt;
        return firmware_;
    }

    // ICoverCalibratorV2: CoverMoving, CalibratorChanging, Connecting, DeviceState.
    int get_interface_version() const override { return 2; }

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
        // Raw flag for disconnect, link-aware value for connect (decision 0009).
        const bool live = connected_.load() && link_up();
        if (!connected && record_disconnect_if_connect_in_flight(connected_.load())) {
            return;
        }
        if (connected && consume_pending_disconnect(live)) {
            return;
        }
        if (connected ? live : !connected_.load()) {
            return;
        }

        if (!connected) {
            teardown_locked();
            ALPACA_LOG_INFO("DeepSkyDad", "Flat panel disconnected");
            return;
        }
        if (connected_.load()) {
            teardown_locked();  // a lost link: start from a clean driver
        }
        // After the teardown joined the poll, so a late on_lost cannot stamp past it (decision 0009 rule 3).
        (void)link_lost_at_.consume();
        std::string firmware;
        util::connect_resolved(
            config_, resolved_, resolver_,
            [this, &firmware](const FlatPanelConnectionConfig& cfg) {
                if (cfg.serial_port.empty()) {
                    throw AlpacaException(
                        "Deep Sky Dad flat panel: set portPath, or choose auto-detect with a panel index",
                        AlpacaError::NotConnected);
                }
                try {
                    firmware = protocol_.connect(cfg);
                    model_known_.store(true);  // the [GFRM] reply named the model
                } catch (const AlpacaException& e) {
                    // Only a vanished node or a port another connected device now holds re-scans.
                    if (util::serial_endpoint_stale(cfg.serial_port)) {
                        throw util::StaleEndpoint(e.what(), e.error_code());
                    }
                    throw;
                }
            },
            "DeepSkyDad");
        {
            std::lock_guard<std::mutex> lock(firmware_mutex_);
            firmware_ = firmware;
        }
        state_.reset();
        if (!state_.start()) {
            const bool lost = !protocol_.link_alive();
            state_.stop_and_join();
            state_.reset();
            {
                std::lock_guard<std::mutex> lock(firmware_mutex_);
                firmware_.clear();
            }
            protocol_.disconnect();
            throw AlpacaException(lost ? "Deep Sky Dad flat panel link lost during connect"
                                       : "Deep Sky Dad flat panel did not answer the first status poll",
                                  lost ? AlpacaError::NotConnected : AlpacaError::DriverException);
        }
        {
            // The calibrator is served from the poll frame: a light left on from a previous session
            // reads Ready from the first frame, with no seeding here.
            std::lock_guard<std::mutex> lock(mutex_);
            calibrator_ready_at_zero_ = false;
            clear_cover_command_locked();
        }
        connected_.store(true);
        ALPACA_LOG_INFO("DeepSkyDad", "Flat panel connected");
    }

    // --- Calibrator ---

    int get_max_brightness() const override {
        ensure_connected();
        return kDeepSkyDadMaxBrightness;
    }

    // Served from the poll frame ([GLON], [GLBR]), so a light switched outside the driver (the
    // vendor's app, a power cycle of the panel) is seen within a poll; CalibratorOn/Off write through.
    int get_brightness() const override {
        // A number cannot say "unknown": a faulted link throws (issue #237).
        const auto reading = served();
        return reading.value.light_on ? reading.value.brightness : 0;
    }

    CalibratorState get_calibrator_state() const override {
        const auto reading = served_or_unknown();
        if (!reading) return CalibratorState::Unknown;
        if (reading->value.light_on) return CalibratorState::Ready;
        // CalibratorOn(0) leaves the panel dark but Ready at zero (ICoverCalibratorV2).
        std::lock_guard<std::mutex> lock(mutex_);
        return calibrator_ready_at_zero_ ? CalibratorState::Ready : CalibratorState::Off;
    }

    bool get_calibrator_changing() const override {
        // [SLBR]/[SLON] take effect within their own exchange; the light never warms up. A faulted link throws, as
        // CalibratorState is Unknown then.
        (void)served();
        return false;
    }

    void calibrator_on(int brightness) override {
        if (brightness < 0 || brightness > kDeepSkyDadMaxBrightness) {
            throw AlpacaException("Brightness " + std::to_string(brightness) + " out of range [0, " +
                                      std::to_string(kDeepSkyDadMaxBrightness) + "]",
                                  AlpacaError::InvalidValue);
        }
        (void)served();
        std::lock_guard<std::mutex> command(command_mutex_);
        // CalibratorOn(0) is Ready at zero (ICoverCalibratorV2, ConformU): the panel is dark,
        // so send the light off rather than an [SLBR0000] the firmware may not accept.
        protocol_.set_light(brightness > 0, brightness);
        {
            std::lock_guard<std::mutex> lock(mutex_);
            calibrator_ready_at_zero_ = brightness == 0;
        }
        state_.write([brightness](FlatPanelStatus& s) {
            s.light_on = brightness > 0;
            if (brightness > 0) s.brightness = brightness;
        });
    }

    void calibrator_off() override {
        (void)served();
        std::lock_guard<std::mutex> command(command_mutex_);
        protocol_.set_light(false, 0);
        {
            std::lock_guard<std::mutex> lock(mutex_);
            calibrator_ready_at_zero_ = false;
        }
        state_.write([](FlatPanelStatus& s) { s.light_on = false; });
    }

    void set_brightness(int brightness) override { calibrator_on(brightness); }

    // The test seams, for seams_for_testing().
    DeepSkyDadCoverCalibratorSeams& seams() { return seams_; }

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return link_lost_at_.consume();
    }

    // --- Cover ---

    CoverState get_cover_state() const override {
        std::optional<util::StateSnapshot<FlatPanelStatus>::Reading> reading;
        try {
            ensure_connected();
            reading = state_.served();
        } catch (const AlpacaException& e) {
            if (e.error_code() != AlpacaError::DriverException) throw;
            ensure_connected();          // a fault that became a loss is NotConnected
            return CoverState::Unknown;  // faulted: ASCOM's word for "cannot tell" (issue #237)
        }
        const auto end = cover_end_for(protocol_.model(), reading->value.cover_raw);
        std::lock_guard<std::mutex> lock(mutex_);
        return cover_state_locked(*reading, end);
    }

    // True exactly while CoverState is Moving. A failed move and a faulted link throw: false would say the flap is
    // still (decision 0030).
    bool get_cover_moving() const override {
        const auto reading = served();
        const auto end = cover_end_for(protocol_.model(), reading.value.cover_raw);
        std::lock_guard<std::mutex> lock(mutex_);
        const auto state = cover_state_locked(reading, end);
        if (cover_failure_) {
            throw AlpacaException("Deep Sky Dad flat panel cover move failed: " + *cover_failure_,
                                  AlpacaError::DriverException);
        }
        return state == CoverState::Moving;
    }

    void open_cover() override { start_cover_move(true); }

    void close_cover() override { start_cover_move(false); }

    // INDI documents no stop command for the flap, so there is nothing to halt it with: the move goes on and stays
    // reported (decision 0030).
    void halt_cover() override {
        ensure_connected();
        throw AlpacaException("The Deep Sky Dad flat panel has no command to stop its flap",
                              AlpacaError::MethodNotImplemented);
    }

    // No per-vendor get_device_state(): the CoverCalibratorDriver base builds it from these getters.

private:
    enum class CoverTarget : std::uint8_t { None, Open, Closed };

    static util::PolledState<FlatPanelStatus>::Config poll_config() {
        return {kStatePollPeriod, kFaultThreshold, 2 * kStatePollPeriod, "Deep Sky Dad flat panel"};
    }
    using Reading = util::StateSnapshot<FlatPanelStatus>::Reading;

    void start_cover_move(bool open) {
        (void)served();
        std::lock_guard<std::mutex> command(command_mutex_);
        protocol_.move_cover(open);  // throws when the panel refused or did not answer: nothing changed
        {
            std::lock_guard<std::mutex> lock(mutex_);
            cover_target_ = open ? CoverTarget::Open : CoverTarget::Closed;
            cover_command_at_ = clock_.now();
            cover_failure_.reset();  // a new command clears the previous failure
        }
        state_.write([](FlatPanelStatus& s) { s.motor_moving = true; });
    }

    // Caller holds mutex_. Records a failed move (kept until the next command or reconnect, as the
    // ASCOM async FAQ requires) the first time a read sees it.
    CoverState cover_state_locked(const Reading& reading, FlatPanelCoverEnd end) const {
        if (cover_failure_) {
            return CoverState::Error;
        }
        const auto& s = reading.value;
        if (cover_target_ == CoverTarget::None) {
            if (s.motor_moving) return CoverState::Moving;
            if (end == FlatPanelCoverEnd::Closed) return CoverState::Closed;
            return end == FlatPanelCoverEnd::Open ? CoverState::Open : CoverState::Unknown;
        }
        // A target still set means no poll since the command found the flap still at the wanted end: note_settled()
        // drops it on the first one that does, before that frame is published.
        const auto now = clock_.now();
        if (now - cover_command_at_ > kMoveTimeout) {
            cover_failure_ = "the flap did not reach its end within " +
                             std::to_string(std::chrono::duration_cast<std::chrono::seconds>(kMoveTimeout).count()) +
                             " s";
            ALPACA_LOG_WARN("DeepSkyDad", "Flat panel cover move failed: " + *cover_failure_);
            return CoverState::Error;
        }
        // The frame's age, not the clock's: an early frame stays served while polls go unanswered.
        if (s.motor_moving || reading.measured_at - cover_command_at_ < kMoveStartGrace) {
            return CoverState::Moving;
        }
        cover_failure_ = "the flap stopped before reaching its end";
        ALPACA_LOG_WARN("DeepSkyDad", "Flat panel cover move failed: " + *cover_failure_);
        return CoverState::Error;
    }

    // A move is over once a poll asked after the command finds the flap still at the wanted end. The poll drops the
    // target then, whether or not a client read the state in between: a target kept past the move would take a later
    // move outside the driver for this one and, 90 s after the command, report it as an Error. A poll asked at the
    // command's own instant counts (a frozen task clock): one that began before the command never publishes, because
    // the command's state write drops it (decision 0010 point 4), so every published frame passes through here.
    void note_settled(const FlatPanelStatus& s, util::TaskClock::clock::time_point asked_at) {
        const auto end = cover_end_for(protocol_.model(), s.cover_raw);
        std::lock_guard<std::mutex> lock(mutex_);
        if (cover_target_ == CoverTarget::None || s.motor_moving || asked_at < cover_command_at_) return;
        if ((cover_target_ == CoverTarget::Open && end == FlatPanelCoverEnd::Open) ||
            (cover_target_ == CoverTarget::Closed && end == FlatPanelCoverEnd::Closed)) {
            cover_target_ = CoverTarget::None;
        }
    }

    void clear_cover_command_locked() {
        cover_target_ = CoverTarget::None;
        cover_failure_.reset();
    }

    void teardown_locked() {
        {
            std::lock_guard<std::mutex> lock(firmware_mutex_);
            firmware_.clear();
        }
        connected_.store(false);
        state_.stop_and_join();
        state_.reset();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            clear_cover_command_locked();
        }
        protocol_.disconnect();
    }

    FlatPanelStatus probe() {
        // An exchange that saw the port gone throws NotConnected and leaves the wrapper's loss verdict set.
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

    bool link_up() const { return protocol_.link_alive() && !state_.link_lost(); }

    void ensure_connected() const {
        if (!connected_.load()) {
            throw AlpacaException("Deep Sky Dad flat panel not connected", AlpacaError::NotConnected);
        }
        if (!link_up()) {
            throw AlpacaException("Deep Sky Dad flat panel link lost; Connect again once the panel is back",
                                  AlpacaError::NotConnected);
        }
    }

    // The polled frame; NotConnected while disconnected or lost, DriverException while faulted.
    Reading served() const {
        ensure_connected();
        return state_.served();
    }

    // Empty when the poll is faulted (a state read answers Unknown then); NotConnected propagates.
    std::optional<Reading> served_or_unknown() const {
        try {
            return served();
        } catch (const AlpacaException& e) {
            if (e.error_code() != AlpacaError::DriverException) throw;
            ensure_connected();
            return std::nullopt;
        }
    }

    util::TaskClock& clock_;
    int device_number_;
    DeepSkyDadCoverCalibratorSeams seams_;  // test seams, bound in the constructor; empty in production
    FlatPanelConnectionConfig config_;
    util::ConnectionResolver<FlatPanelConnectionConfig> resolver_;
    bool resolved_ = false;
    std::atomic<bool> connected_{false};
    std::atomic<bool> model_known_{false};  // set once a handshake has read the model; kept across a disconnect
    DeepSkyDadFlatPanelProtocolWrapper protocol_;
    util::LinkLostStamp link_lost_at_;  // decision 0009 rule 3; consumed by the next Connect

    // Lock order: transition_mutex_ -> command_mutex_ (an I/O-level lock: the command's wire
    // exchange and its state commit) -> mutex_ (short state leaf). Getters take mutex_ only.
    std::mutex transition_mutex_;
    std::mutex command_mutex_;
    mutable std::mutex mutex_;
    // CalibratorOn(0): Ready with the panel dark, which the frame alone cannot say.
    bool calibrator_ready_at_zero_ = false;
    CoverTarget cover_target_ = CoverTarget::None;
    util::TaskClock::clock::time_point cover_command_at_{};
    mutable std::optional<std::string> cover_failure_;  // set by the first read that sees the failure

    mutable std::mutex firmware_mutex_;
    std::string firmware_;

    // Declared last: the poll body touches everything above, so the module (whose destructor joins) goes first.
    util::OperationGeneration state_poll_generation_;
    util::PolledState<FlatPanelStatus> state_;
};

std::unique_ptr<CoverCalibratorDriver> create_deepskydad_covercalibrator(int device_number,
                                                                         const std::string& serial_port,
                                                                         util::TaskClock& clock) {
    FlatPanelConnectionConfig config;
    config.serial_port = serial_port;
    return std::make_unique<DeepSkyDadCoverCalibratorDriver>(
        device_number, std::move(config), util::ConnectionResolver<FlatPanelConnectionConfig>{}, clock);
}

std::unique_ptr<CoverCalibratorDriver> create_deepskydad_covercalibrator_deferred(
    int device_number, util::ConnectionResolver<FlatPanelConnectionConfig> resolver, util::TaskClock& clock) {
    if (!resolver) {
        throw AlpacaException("Deep Sky Dad flat panel: a connection resolver is required", AlpacaError::InvalidValue);
    }
    return std::make_unique<DeepSkyDadCoverCalibratorDriver>(device_number, FlatPanelConnectionConfig{},
                                                             std::move(resolver), clock);
}

std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(CoverCalibratorDriver& driver) {
    return dynamic_cast<DeepSkyDadCoverCalibratorDriver&>(driver).consume_link_lost_at_for_testing();
}

DeepSkyDadCoverCalibratorSeams& seams_for_testing(CoverCalibratorDriver& driver) {
    return dynamic_cast<DeepSkyDadCoverCalibratorDriver&>(driver).seams();
}

FlatPanelConnectionConfig resolve_deepskydad_flatpanel_by_index(int panel_index) {
    const auto ports = enumerate_deepskydad_flatpanel_ports();
    if (ports.empty()) {
        throw AlpacaException(util::serial_auto_detect_failed_message("Deep Sky Dad flat panel"),
                              AlpacaError::NotConnected);
    }
    if (panel_index < 0 || panel_index >= static_cast<int>(ports.size())) {
        throw AlpacaException("Flat panel index " + std::to_string(panel_index) + " out of range (detected " +
                                  std::to_string(ports.size()) + ")",
                              AlpacaError::NotConnected);
    }
    FlatPanelConnectionConfig config;
    config.serial_port = ports[static_cast<std::size_t>(panel_index)].port_path;
    config.auto_detect_index = panel_index;
    ALPACA_LOG_INFO("DeepSkyDad", "Auto-detected flat panel at " + config.serial_port);
    return config;
}

std::unique_ptr<CoverCalibratorDriver> create_deepskydad_covercalibrator_by_index(int device_number, int panel_index) {
    // The scan runs at connect, never here (serial-autodetect rules, #659).
    return create_deepskydad_covercalibrator_deferred(
        device_number, [panel_index] { return resolve_deepskydad_flatpanel_by_index(panel_index); });
}

}  // namespace alpacacore::vendor::deepskydad
