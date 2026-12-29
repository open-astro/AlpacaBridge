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
#include <alpacacore/util/device_name.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/polled_state.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/primalucelab/primalucelab_alto_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_alto_link.h>
#include <alpacacore/version.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace alpacacore::vendor::primalucelab {

namespace {

// One exchange a poll where the unit answers POSITION and STATUS in one get (two otherwise, ~30 ms each).
constexpr auto kStatePollPeriod = std::chrono::milliseconds(500);
constexpr int kFaultThreshold = 3;
// After the POSITION set the motor may take a moment to report running: until a poll measured this long after the
// command says otherwise, an unfinished move reads Moving (the Deep Sky Dad driver's grace).
constexpr auto kMoveStartGrace = std::chrono::seconds(3);
// A move that has not reached its end by then is a failed move. INDI sets no bound; a full travel took about 35 s on
// the rig's ALTO-1 and 36 s on its ALTO-2, so this leaves room for the larger, untested ALTO-3 and ALTO-3L.
constexpr auto kMoveTimeout = std::chrono::seconds(120);
// A MOT_STOP with no answer is sent again, this many times in all. Each try waits at most 2 s for the port to take it,
// then at most 1 s for the reply.
constexpr int kStopTries = 3;
constexpr const char* kLog = "PrimaLuceLab";

enum class AltoEnd : std::uint8_t { Closed, Open, Neither };

// INDI alto.cpp ends a park or unpark when POSITION equals the target exactly; a still ALTO-1 and ALTO-2 read exactly
// 0 closed and 100 open on the rig.
AltoEnd end_of(int position) {
    if (position <= kAltoClosedPosition) return AltoEnd::Closed;
    if (position >= kAltoOpenPosition) return AltoEnd::Open;
    return AltoEnd::Neither;
}

}  // namespace

class PrimaLuceAltoDriver : public CoverCalibratorDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    PrimaLuceAltoDriver(int device_number, PrimaLuceConnectionConfig config,
                        util::ConnectionResolver<PrimaLuceConnectionConfig> resolver = {},
                        util::TaskClock& clock = util::default_task_clock())
        : AsyncConnectable("PrimaLuceLab"),
          clock_(clock),
          device_number_(device_number),
          config_(std::move(config)),
          resolver_(std::move(resolver)),
          state_(
              clock_, state_poll_generation_, poll_config(), [this] { return probe(); },
              // A port the link saw gone is already released; its disconnect() would clear the loss reason
              // get_link_fault() keeps until the next Connect or Disconnect (decision 0009 rule 5).
              [this] {
                  // Decision 0009 rule 3: first detection wins, so a loss the probe already stamped keeps its time.
                  link_lost_at_.note(clock_.now());
                  if (link_.link_alive()) link_.disconnect();
              }) {}

    ~PrimaLuceAltoDriver() override {
        // Blocks new connection tasks, then joins the in-flight one: first, before members it touches die.
        shutdown_connection();
        state_.stop_and_join();
        // The teardown throws nothing (it stops the poll, clears state and closes the port).
        std::lock_guard<std::mutex> transition(transition_mutex_);
        if (connected_.load()) teardown_locked();
    }

    // --- Common Alpaca device interface ---

    int get_device_number() const override { return device_number_; }

    // Decision 0024: the brand and the product until a MODNAME reply has named the model.
    std::string get_name() const override {
        std::lock_guard<std::mutex> lock(identity_mutex_);
        return info_.modname.empty() ? std::string("PrimaLuceLab ALTO")
                                     : util::branded_name("PrimaLuceLab", info_.modname);
    }

    DeviceType get_device_type() const override { return DeviceType::CoverCalibrator; }

    std::string fallback_unique_id() const override { return "PRIMALUCELAB_ALTO_" + std::to_string(device_number_); }

    std::string get_description() const override {
        std::lock_guard<std::mutex> lock(identity_mutex_);
        std::string d = "PrimaLuceLab ALTO telescope cover motor over USB serial";
        if (!port_.empty()) d += " on " + port_;
        if (!info_.serial.empty()) d += ", SN " + info_.serial;
        return d;
    }

    std::string get_driver_info() const override { return "AlpacaCore PrimaLuceLab ALTO CoverCalibrator Driver"; }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    // SWVERS.SWAPP read at connect; web UI only, never DriverInfo. Hidden while disconnected.
    std::optional<std::string> get_device_firmware() const override {
        if (!connected_.load()) return std::nullopt;
        std::lock_guard<std::mutex> lock(identity_mutex_);
        if (info_.firmware.empty()) return std::nullopt;
        return info_.firmware;
    }

    // ICoverCalibratorV2: CoverMoving, CalibratorChanging, Connecting, DeviceState.
    int get_interface_version() const override { return 2; }

    bool get_connected() const override { return connected_.load() && link_up(); }

    std::string get_link_fault() const override {
        if (auto lost = link_.link_fault(); !lost.empty()) return lost;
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
            ALPACA_LOG_INFO(kLog, "ALTO disconnected");
            return;
        }
        if (connected_.load()) {
            teardown_locked();  // a lost link: start from a clean driver
        }
        (void)link_lost_at_.consume();  // the relink consumes the loss stamp (decision 0009 rule 3)
        AltoInfo info;
        std::string port;
        util::connect_resolved(
            config_, resolved_, resolver_,
            [this, &info, &port](const PrimaLuceConnectionConfig& cfg) {
                if (cfg.serial_port.empty()) {
                    throw AlpacaException("PrimaLuceLab ALTO: set portPath, or choose auto-detect with an index",
                                          AlpacaError::NotConnected);
                }
                try {
                    info = link_.connect(cfg);
                    port = cfg.serial_port;
                } catch (const AlpacaException& e) {
                    // Only a vanished node, or a port another kind of device now holds, re-scans.
                    if (util::serial_endpoint_stale(cfg.serial_port)) {
                        throw util::StaleEndpoint(e.what(), e.error_code());
                    }
                    throw;
                }
            },
            kLog);
        {
            // Kept across a disconnect, so the Name stays the model once one was read.
            std::lock_guard<std::mutex> lock(identity_mutex_);
            info_ = info;
            port_ = port;
        }
        state_.reset();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            last_probe_error_.clear();
        }
        if (!state_.start()) {
            const bool lost = !link_.link_alive();
            state_.stop_and_join();
            state_.reset();
            link_.disconnect();
            // The poll's own reason, so an ALTO without 12 V says so instead of reading as a dead link (#3601).
            std::string why = "PrimaLuceLab ALTO did not answer the first status poll";
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!last_probe_error_.empty()) {
                    why = "PrimaLuceLab ALTO's first status poll failed: " + last_probe_error_;
                }
            }
            throw AlpacaException(lost ? "PrimaLuceLab ALTO link lost during connect" : why,
                                  lost ? AlpacaError::NotConnected : AlpacaError::DriverException);
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            clear_cover_command_locked();
        }
        connected_.store(true);
        ALPACA_LOG_INFO(kLog, "ALTO connected");
    }

    // --- Calibrator: not present (a GIOTTO panel is its own device) ---

    int get_max_brightness() const override {
        ensure_connected();
        throw AlpacaException("The ALTO has no calibrator", AlpacaError::PropertyNotImplemented);
    }

    int get_brightness() const override {
        ensure_connected();
        throw AlpacaException("The ALTO has no calibrator", AlpacaError::PropertyNotImplemented);
    }

    CalibratorState get_calibrator_state() const override {
        ensure_connected();
        return CalibratorState::NotPresent;
    }

    // ICoverCalibratorV2: false when the calibrator is not present.
    bool get_calibrator_changing() const override {
        ensure_connected();
        return false;
    }

    // No calibrator: connection check first, then MethodNotImplemented (the Gemini Flat Panel Lite's cover,
    // issue #1919): CalibratorState only reports NotPresent after a connect.
    void calibrator_on(int /*brightness*/) override {
        ensure_connected();
        throw AlpacaException("The ALTO has no calibrator", AlpacaError::MethodNotImplemented);
    }

    void calibrator_off() override {
        ensure_connected();
        throw AlpacaException("The ALTO has no calibrator", AlpacaError::MethodNotImplemented);
    }

    void set_brightness(int brightness) override { calibrator_on(brightness); }

    void set_connect_task_spawn_for_testing(std::function<std::thread(std::function<void()>)> spawn) {
        AsyncConnectable::set_connection_spawn_for_testing(std::move(spawn));
    }

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return link_lost_at_.consume();
    }

    // --- Cover ---

    CoverState get_cover_state() const override {
        std::optional<Reading> reading;
        try {
            ensure_connected();
            reading = state_.served();
        } catch (const AlpacaException& e) {
            if (e.error_code() != AlpacaError::DriverException) throw;
            ensure_connected();          // a fault that became a loss is NotConnected
            return CoverState::Unknown;  // faulted: ASCOM's word for "cannot tell" (issue #237)
        }
        std::lock_guard<std::mutex> lock(mutex_);
        return cover_state_locked(*reading);
    }

    bool get_cover_moving() const override { return get_cover_state() == CoverState::Moving; }

    void open_cover() override { start_cover_move(true); }

    void close_cover() override { start_cover_move(false); }

    // The ALTO has a stop (MOT_STOP). It is sent while the status poll is faulted too: only a missing link withholds
    // it. A stop with no answer is sent again, then raised with the move still reported (#3914). Any reply that is not
    // a refusal counts as taken: no source shows the words a real ALTO answers a stop with. Then CoverState stops
    // reporting Moving at once, as ConformU requires after HaltCover, and reads the end the arm stopped at, or Unknown
    // part-way.
    void halt_cover() override {
        ensure_connected();
        std::lock_guard<std::mutex> command(command_mutex_);
        auto answer = PrimaLuceAck::Silent;
        for (int tries = 0; tries < kStopTries && answer == PrimaLuceAck::Silent; ++tries) {
            answer = link_.stop();
        }
        if (answer == PrimaLuceAck::Refused) {
            throw AlpacaException("PrimaLuceLab ALTO refused the stop", AlpacaError::DriverException);
        }
        if (answer == PrimaLuceAck::Silent) {
            throw AlpacaException("PrimaLuceLab ALTO did not answer the stop; the cover may still be moving",
                                  AlpacaError::DriverException);
        }
        std::lock_guard<std::mutex> lock(mutex_);
        cover_target_ = CoverTarget::None;
        cover_halted_ = true;
        cover_failure_.reset();
    }

    // No per-vendor get_device_state(): the CoverCalibratorDriver base builds it from these getters.

private:
    enum class CoverTarget : std::uint8_t { None, Open, Closed };
    using Reading = util::StateSnapshot<AltoStatus>::Reading;

    static util::PolledState<AltoStatus>::Config poll_config() {
        return {kStatePollPeriod, kFaultThreshold, 2 * kStatePollPeriod, "PrimaLuceLab ALTO"};
    }

    void start_cover_move(bool open) {
        (void)served();
        std::lock_guard<std::mutex> command(command_mutex_);
        ensure_connected();  // a Disconnect that came in meanwhile: send nothing
        const int target = open ? kAltoOpenPosition : kAltoClosedPosition;
        // A Silent answer is no error: the move is watched through the status frame (INDI's set reads no reply).
        if (link_.move_to(target) == PrimaLuceAck::Refused) {
            throw AlpacaException(std::string("PrimaLuceLab ALTO refused to ") + (open ? "open" : "close") +
                                      "; check it is calibrated in PrimaLuceLab's software",
                                  AlpacaError::DriverException);
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            cover_target_ = open ? CoverTarget::Open : CoverTarget::Closed;
            cover_command_at_ = clock_.now();
            cover_halted_ = false;
            cover_failure_.reset();  // a new command clears the previous failure
        }
        state_.write([](AltoStatus& s) { s.moving = true; });
    }

    // Caller holds mutex_. Records a failed move (kept until the next command or reconnect, as the ASCOM async FAQ
    // requires) the first time a read sees it.
    CoverState cover_state_locked(const Reading& reading) const {
        if (cover_failure_) return CoverState::Error;
        const auto& s = reading.value;
        const AltoEnd end = end_of(s.position);
        if (cover_target_ == CoverTarget::None) {
            if (s.moving && !cover_halted_) return CoverState::Moving;  // moved by PrimaLuceLab's software or by hand
            if (s.moving) return CoverState::Unknown;  // halted: no longer reported while the motor stops
            if (end == AltoEnd::Closed) return CoverState::Closed;
            if (end == AltoEnd::Open) return CoverState::Open;
            return CoverState::Unknown;
        }
        // A target still set means no poll since the command found the motor still at the wanted end: note_settled()
        // drops it on the first one that does, before that frame is published.
        const auto now = clock_.now();
        const bool fresh = reading.measured_at > cover_command_at_;  // polled after the command
        if (now - cover_command_at_ > kMoveTimeout) {
            cover_failure_ = "the ALTO did not reach its end within " +
                             std::to_string(std::chrono::duration_cast<std::chrono::seconds>(kMoveTimeout).count()) +
                             " s";
            ALPACA_LOG_WARN(kLog, "ALTO cover move failed: " + *cover_failure_);
            return CoverState::Error;
        }
        if (!fresh || s.moving || now - cover_command_at_ < kMoveStartGrace) {
            return CoverState::Moving;
        }
        cover_failure_ = "the ALTO stopped at position " + std::to_string(s.position) + " before reaching its end";
        ALPACA_LOG_WARN(kLog, "ALTO cover move failed: " + *cover_failure_);
        return CoverState::Error;
    }

    // A move is over once a poll asked after the command finds the motor still at the wanted end. The poll drops the
    // target then, whether or not a client read the state in between: a target kept past the move would take a later
    // move outside the driver for this one and, 120 s after the command, report it as an Error. A poll asked at the
    // command's own instant counts (a frozen task clock): one that began before the command never publishes, because
    // the command's state_.write() drops it (decision 0010 point 4), so every published frame passes through here.
    void note_settled(const AltoStatus& s, util::TaskClock::clock::time_point asked_at) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (cover_target_ == CoverTarget::None || s.moving || asked_at < cover_command_at_) return;
        const AltoEnd end = end_of(s.position);
        if ((cover_target_ == CoverTarget::Open && end == AltoEnd::Open) ||
            (cover_target_ == CoverTarget::Closed && end == AltoEnd::Closed)) {
            cover_target_ = CoverTarget::None;
        }
    }

    void clear_cover_command_locked() {
        cover_target_ = CoverTarget::None;
        cover_halted_ = false;
        cover_failure_.reset();
    }

    void teardown_locked() {
        {
            // A command in flight commits before the state is cleared, never into the next connection's, and one that
            // still waits for the lock finds the driver disconnected and sends nothing.
            std::lock_guard<std::mutex> command(command_mutex_);
            connected_.store(false);
        }
        state_.stop_and_join();
        state_.reset();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            clear_cover_command_locked();
        }
        link_.disconnect();
    }

    AltoStatus probe() {
        // An exchange that saw the port gone throws NotConnected and leaves the link's loss verdict set.
        try {
            const auto asked_at = clock_.now();
            AltoStatus s = link_.status();
            note_settled(s, asked_at);
            {
                std::lock_guard<std::mutex> lock(mutex_);
                last_probe_error_.clear();  // a good poll leaves no stale reason behind
            }
            return s;
        } catch (const std::exception& e) {
            // Every throw on the link is an std::exception; a catch (...) arm would be a line no test can reach.
            {
                std::lock_guard<std::mutex> lock(mutex_);
                last_probe_error_ = e.what();
            }
            if (!link_.link_alive()) {
                link_lost_at_.note(clock_.now());
                state_.lose_link();
            }
            throw;
        }
    }

    bool link_up() const { return link_.link_alive() && !state_.link_lost(); }

    void ensure_connected() const {
        if (!connected_.load()) {
            throw AlpacaException("PrimaLuceLab ALTO not connected", AlpacaError::NotConnected);
        }
        if (!link_up()) {
            throw AlpacaException("PrimaLuceLab ALTO link lost; Connect again once the ALTO is back",
                                  AlpacaError::NotConnected);
        }
    }

    // The polled frame; NotConnected while disconnected or lost, DriverException while faulted.
    Reading served() const {
        ensure_connected();
        return state_.served();
    }

    util::TaskClock& clock_;
    int device_number_;
    PrimaLuceConnectionConfig config_;
    util::ConnectionResolver<PrimaLuceConnectionConfig> resolver_;
    bool resolved_ = false;
    std::atomic<bool> connected_{false};
    // mutable: link_alive() and link_fault() are const; the link's own state is lock-free or under its own locks.
    mutable AltoLink link_;

    // Lock order: transition_mutex_ -> command_mutex_ (an I/O-level lock: the command's wire exchange and its state
    // commit; teardown_locked() takes it to unpublish the connection) -> mutex_ (short state leaf). Getters take mutex_
    // only.
    std::mutex transition_mutex_;
    std::mutex command_mutex_;
    mutable std::mutex mutex_;
    CoverTarget cover_target_ = CoverTarget::None;
    util::TaskClock::clock::time_point cover_command_at_{};
    bool cover_halted_ = false;
    mutable std::optional<std::string> cover_failure_;  // set by the first read that sees the failure
    std::string last_probe_error_;  // the last failed state poll's reason, for the Connect error (#3601)

    mutable std::mutex identity_mutex_;  // leaf
    AltoInfo info_;
    std::string port_;

    // Declared last: the poll body touches everything above, so the module (whose destructor joins) goes first.
    util::LinkLostStamp link_lost_at_;  // decision 0009 rule 3; consumed by the next Connect. Outlives state_'s poll
    util::OperationGeneration state_poll_generation_;
    util::PolledState<AltoStatus> state_;
};

std::unique_ptr<CoverCalibratorDriver> create_primalucelab_alto(int device_number, const std::string& serial_port,
                                                                util::TaskClock& clock) {
    PrimaLuceConnectionConfig config;
    config.serial_port = serial_port;
    return std::make_unique<PrimaLuceAltoDriver>(device_number, std::move(config),
                                                 util::ConnectionResolver<PrimaLuceConnectionConfig>{}, clock);
}

std::unique_ptr<CoverCalibratorDriver> create_primalucelab_alto_deferred(
    int device_number, util::ConnectionResolver<PrimaLuceConnectionConfig> resolver, util::TaskClock& clock) {
    if (!resolver) {
        throw AlpacaException("PrimaLuceLab ALTO: a connection resolver is required", AlpacaError::InvalidValue);
    }
    return std::make_unique<PrimaLuceAltoDriver>(device_number, PrimaLuceConnectionConfig{}, std::move(resolver),
                                                 clock);
}

void set_connection_spawn_for_testing(CoverCalibratorDriver& driver,
                                      std::function<std::thread(std::function<void()>)> spawn) {
    if (auto* alto = dynamic_cast<PrimaLuceAltoDriver*>(&driver)) {
        alto->set_connect_task_spawn_for_testing(std::move(spawn));
    }
}

std::optional<util::TaskClock::clock::time_point> consume_primalucelab_alto_link_lost_at_for_testing(
    CoverCalibratorDriver& driver) {
    return dynamic_cast<PrimaLuceAltoDriver&>(driver).consume_link_lost_at_for_testing();
}

PrimaLuceConnectionConfig resolve_primalucelab_alto_by_index(int alto_index,
                                                             const catalog::AttachedDeviceRoots& roots) {
    const auto ports = enumerate_primalucelab_alto_ports(roots);
    if (ports.empty()) {
        throw AlpacaException(util::serial_auto_detect_failed_message("PrimaLuceLab ALTO"), AlpacaError::NotConnected);
    }
    if (alto_index < 0 || alto_index >= static_cast<int>(ports.size())) {
        throw AlpacaException("ALTO index " + std::to_string(alto_index) + " out of range (detected " +
                                  std::to_string(ports.size()) + ")",
                              AlpacaError::InvalidValue);
    }
    PrimaLuceConnectionConfig config;
    config.serial_port = ports[static_cast<std::size_t>(alto_index)].port_path;
    ALPACA_LOG_INFO(kLog, "Auto-detected ALTO at " + config.serial_port);
    return config;
}

std::unique_ptr<CoverCalibratorDriver> create_primalucelab_alto_by_index(int device_number, int alto_index,
                                                                         util::TaskClock& clock) {
    // The scan runs at connect, never here (serial-autodetect rules, #659).
    return create_primalucelab_alto_deferred(
        device_number, [alto_index] { return resolve_primalucelab_alto_by_index(alto_index); }, clock);
}

}  // namespace alpacacore::vendor::primalucelab
