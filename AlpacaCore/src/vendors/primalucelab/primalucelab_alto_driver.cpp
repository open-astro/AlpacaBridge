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
#include <alpacacore/util/polled_state.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/primalucelab/primalucelab_alto_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_alto_link.h>
#include <alpacacore/version.h>

#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "primalucelab_unit.h"

namespace alpacacore::vendor::primalucelab {

namespace {

// After the POSITION set the motor may take a moment to report running: until a poll measured this long after the
// command says otherwise, an unfinished move reads Moving (the Deep Sky Dad driver's grace).
constexpr auto kMoveStartGrace = std::chrono::seconds(3);
// A move that has not reached its end by then is a failed move. INDI sets no bound; a full travel took about 35 s on
// the rig's ALTO-1 and 36 s on its ALTO-2, so this leaves room for the larger, untested ALTO-3 and ALTO-3L.
constexpr auto kMoveTimeout = std::chrono::seconds(120);
// A MOT_STOP that was not written or has no answer is sent again, this many times in all. Each try waits at most 2 s
// for the port to take it (util::SerialLink::write_all()), then at most the link's 1 s reply timeout.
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
          unit_(detail::kAltoNames, std::move(config), std::move(resolver), clock, [this] { return poll_frame(); }) {
        seams_.connection_spawn.bind_sink(
            [this](util::TestSpawn::Spawn spawn) { set_connection_spawn_for_testing(std::move(spawn)); });
    }

    ~PrimaLuceAltoDriver() override {
        // Blocks new connection tasks, then joins the in-flight one: first, before members it touches die.
        shutdown_connection();
        // The teardown throws nothing (it stops the poll, clears state and closes the port).
        std::lock_guard<std::mutex> transition(transition_mutex_);
        if (unit_.published()) teardown_locked();
    }

    // --- Common Alpaca device interface ---

    int get_device_number() const override { return device_number_; }

    std::string get_name() const override { return unit_.name(); }

    DeviceType get_device_type() const override { return DeviceType::CoverCalibrator; }

    std::string fallback_unique_id() const override { return "PRIMALUCELAB_ALTO_" + std::to_string(device_number_); }

    std::string get_description() const override {
        return unit_.description("PrimaLuceLab ALTO telescope cover motor over USB serial");
    }

    std::string get_driver_info() const override { return "AlpacaCore PrimaLuceLab ALTO CoverCalibrator Driver"; }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    // SWVERS.SWAPP read at connect; web UI only, never DriverInfo. Hidden while disconnected.
    std::optional<std::string> get_device_firmware() const override { return unit_.firmware(); }

    // ICoverCalibratorV2: CoverMoving, CalibratorChanging, Connecting, DeviceState.
    int get_interface_version() const override { return 2; }

    bool get_connected() const override { return unit_.published().load() && unit_.link_up(); }

    std::string get_link_fault() const override { return unit_.link_fault(); }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    void set_connected(bool connected) override {
        // A connect is a multi-second handshake: serialise set_connected() against itself (#528).
        std::lock_guard<std::mutex> transition(transition_mutex_);
        // Raw flag for disconnect, link-aware value for connect (decision 0009).
        const bool live = get_connected();
        if (!connected && record_disconnect_if_connect_in_flight(unit_.published())) {
            return;
        }
        if (connected && consume_pending_disconnect(live)) {
            return;
        }
        if (connected ? live : !unit_.published()) {
            return;
        }

        if (!connected) {
            teardown_locked();
            ALPACA_LOG_INFO(kLog, "ALTO disconnected");
            return;
        }
        if (unit_.published()) {
            teardown_locked();  // a lost link: start from a clean driver
        }
        (void)unit_.open();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            clear_cover_command_locked();
        }
        unit_.publish();
        ALPACA_LOG_INFO(kLog, "ALTO connected");
    }

    // --- Calibrator: not present (a GIOTTO panel is its own device) ---

    int get_max_brightness() const override {
        unit_.ensure_connected();
        throw AlpacaException("The ALTO has no calibrator", AlpacaError::PropertyNotImplemented);
    }

    int get_brightness() const override {
        unit_.ensure_connected();
        throw AlpacaException("The ALTO has no calibrator", AlpacaError::PropertyNotImplemented);
    }

    CalibratorState get_calibrator_state() const override {
        unit_.ensure_connected();
        return CalibratorState::NotPresent;
    }

    // ICoverCalibratorV2: false when the calibrator is not present.
    bool get_calibrator_changing() const override {
        unit_.ensure_connected();
        return false;
    }

    // No calibrator: connection check first, then MethodNotImplemented (the Gemini Flat Panel Lite's cover,
    // issue #1919): CalibratorState only reports NotPresent after a connect.
    void calibrator_on(int /*brightness*/) override {
        unit_.ensure_connected();
        throw AlpacaException("The ALTO has no calibrator", AlpacaError::MethodNotImplemented);
    }

    void calibrator_off() override {
        unit_.ensure_connected();
        throw AlpacaException("The ALTO has no calibrator", AlpacaError::MethodNotImplemented);
    }

    void set_brightness(int brightness) override { calibrator_on(brightness); }

    // The test seams, for alto_seams_for_testing().
    PrimaLuceAltoSeams& seams() { return seams_; }

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return unit_.consume_link_lost_at();
    }

    // --- Cover ---

    CoverState get_cover_state() const override {
        std::optional<Reading> reading;
        try {
            reading = unit_.served();
        } catch (const AlpacaException& e) {
            if (e.error_code() != AlpacaError::DriverException) throw;
            unit_.ensure_connected();    // a fault that became a loss is NotConnected
            return CoverState::Unknown;  // faulted: ASCOM's word for "cannot tell" (issue #237)
        }
        std::lock_guard<std::mutex> lock(mutex_);
        return cover_state_locked(*reading);
    }

    // True exactly while CoverState is Moving. A failed move and a faulted link throw: false would say the cover is
    // still (decision 0030).
    bool get_cover_moving() const override {
        const auto reading = unit_.served();
        std::lock_guard<std::mutex> lock(mutex_);
        const auto state = cover_state_locked(reading);
        if (cover_failure_) {
            throw AlpacaException("ALTO cover move failed: " + *cover_failure_, AlpacaError::DriverException);
        }
        return state == CoverState::Moving;
    }

    void open_cover() override { start_cover_move(true); }

    void close_cover() override { start_cover_move(false); }

    // The ALTO has a stop (MOT_STOP). It is sent while the status poll is faulted too: a stop is refused only without a
    // link. A stop that was not written or has no answer is sent again, then raised with the move still reported. Any
    // reply that is not a refusal counts as taken: no source shows the words a real ALTO answers a stop with (#3914).
    // Then CoverState stops reporting Moving at once, as ConformU requires after HaltCover, and reads the end the arm
    // stopped at, or Unknown part-way.
    void halt_cover() override {
        unit_.ensure_connected();
        std::lock_guard<std::mutex> command(command_mutex_);
        auto answer = PrimaLuceAck::Silent;
        for (int tries = 0; tries < kStopTries && answer == PrimaLuceAck::Silent; ++tries) {
            try {
                answer = unit_.link().stop();
            } catch (const detail::NotWritten& e) {  // a failed try, as one with no answer (#3922)
                ALPACA_LOG_WARN(kLog, std::string("ALTO stop not sent: ") + e.what());
            }
        }
        if (answer == PrimaLuceAck::Refused || answer == PrimaLuceAck::Silent) {
            throw AlpacaException(answer == PrimaLuceAck::Refused
                                      ? "PrimaLuceLab ALTO refused the stop"
                                      : "PrimaLuceLab ALTO did not answer the stop; the cover may still be moving",
                                  AlpacaError::DriverException);
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            cover_target_ = CoverTarget::None;
            cover_failure_.reset();
        }
        unit_.state().write([](AltoStatus& s) { s.halted = s.moving; });
    }

    // No per-vendor get_device_state(): the CoverCalibratorDriver base builds it from these getters.

private:
    enum class CoverTarget : std::uint8_t { None, Open, Closed };
    using Reading = util::PolledState<AltoStatus>::Reading;

    void start_cover_move(bool open) {
        (void)unit_.served();
        std::lock_guard<std::mutex> command(command_mutex_);
        unit_.ensure_connected();  // a Disconnect that came in meanwhile: send nothing
        const int target = open ? kAltoOpenPosition : kAltoClosedPosition;
        // A Silent answer is no error: the move is watched through the status frame (INDI's set reads no reply).
        if (unit_.link().move_to(target) == PrimaLuceAck::Refused) {
            throw AlpacaException(std::string("PrimaLuceLab ALTO refused to ") + (open ? "open" : "close") +
                                      "; check it is calibrated in PrimaLuceLab's software",
                                  AlpacaError::DriverException);
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            cover_target_ = open ? CoverTarget::Open : CoverTarget::Closed;
            cover_command_at_ = clock_.now();
            cover_failure_.reset();  // a new command clears the previous failure
        }
        unit_.state().write([](AltoStatus& s) {
            s.moving = true;
            s.halted = false;
        });
    }

    // Caller holds mutex_. Records a failed move (kept until the next command or reconnect, as the ASCOM async FAQ
    // requires) the first time a read sees it.
    CoverState cover_state_locked(const Reading& reading) const {
        if (cover_failure_) return CoverState::Error;
        const auto& s = reading.value;
        const AltoEnd end = end_of(s.position);
        if (cover_target_ == CoverTarget::None) {
            if (s.moving && !s.halted) return CoverState::Moving;  // moved by PrimaLuceLab's software or by hand
            if (s.moving) return CoverState::Unknown;              // halted: no longer reported while the motor stops
            if (end == AltoEnd::Closed) return CoverState::Closed;
            if (end == AltoEnd::Open) return CoverState::Open;
            return CoverState::Unknown;
        }
        // A target still set means no poll since the command found the motor still at the wanted end: note_settled()
        // drops it on the first one that does, before that frame is published.
        const auto now = clock_.now();
        if (now - cover_command_at_ > kMoveTimeout) {
            cover_failure_ = "the ALTO did not reach its end within " +
                             std::to_string(std::chrono::duration_cast<std::chrono::seconds>(kMoveTimeout).count()) +
                             " s";
            ALPACA_LOG_WARN(kLog, "ALTO cover move failed: " + *cover_failure_);
            return CoverState::Error;
        }
        // The frame's age, not the clock's: an early frame stays served while polls go unanswered.
        if (s.moving || reading.measured_at - cover_command_at_ < kMoveStartGrace) {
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
    // the command's state write drops it (decision 0010 point 4), so every published frame passes through here.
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
        cover_failure_.reset();
    }

    void teardown_locked() {
        {
            // A command in flight commits before the frame is reset, never into the next connection's.
            std::lock_guard<std::mutex> command(command_mutex_);
            unit_.unpublish();
        }
        unit_.close();
        std::lock_guard<std::mutex> lock(mutex_);
        clear_cover_command_locked();
    }

    AltoStatus poll_frame() {
        const auto asked_at = clock_.now();
        AltoStatus s = unit_.link().status();
        // A halt holds while the motor runs down and ends with the first frame that shows it stopped: a movement seen
        // after that is a new one.
        const auto held = unit_.state().read();
        s.halted = s.moving && held && held->value.halted;
        note_settled(s, asked_at);
        return s;
    }

    util::TaskClock& clock_;
    int device_number_;
    PrimaLuceAltoSeams seams_;  // test seams, bound in the constructor; empty in production

    // Lock order: transition_mutex_ -> command_mutex_ (an I/O-level lock: the command's wire exchange and its state
    // commit; teardown_locked() takes it to unpublish the unit) -> mutex_ (short state leaf). Getters take mutex_ only.
    std::mutex transition_mutex_;
    std::mutex command_mutex_;
    mutable std::mutex mutex_;
    CoverTarget cover_target_ = CoverTarget::None;
    util::TaskClock::clock::time_point cover_command_at_{};
    mutable std::optional<std::string> cover_failure_;  // set by the first read that sees the failure

    // Declared last: its poll touches everything above, and its destructor joins it.
    detail::UnitHolder<AltoLink, AltoStatus> unit_;
};

std::unique_ptr<CoverCalibratorDriver> create_primalucelab_alto(int device_number, const std::string& serial_port,
                                                                util::TaskClock& clock) {
    return detail::create_unit<PrimaLuceAltoDriver>(device_number, serial_port, clock);
}

std::unique_ptr<CoverCalibratorDriver> create_primalucelab_alto_deferred(
    int device_number, util::ConnectionResolver<PrimaLuceConnectionConfig> resolver, util::TaskClock& clock) {
    return detail::create_unit_deferred<PrimaLuceAltoDriver>(detail::kAltoNames, device_number, std::move(resolver),
                                                             clock);
}

PrimaLuceAltoSeams& alto_seams_for_testing(CoverCalibratorDriver& driver) {
    return dynamic_cast<PrimaLuceAltoDriver&>(driver).seams();
}

std::optional<util::TaskClock::clock::time_point> consume_primalucelab_alto_link_lost_at_for_testing(
    CoverCalibratorDriver& driver) {
    return dynamic_cast<PrimaLuceAltoDriver&>(driver).consume_link_lost_at_for_testing();
}

PrimaLuceConnectionConfig resolve_primalucelab_alto_by_index(int alto_index,
                                                             const catalog::AttachedDeviceRoots& roots) {
    return detail::unit_port_by_index(detail::kAltoNames, enumerate_primalucelab_alto_ports(roots), alto_index);
}

std::unique_ptr<CoverCalibratorDriver> create_primalucelab_alto_by_index(int device_number, int alto_index,
                                                                         util::TaskClock& clock) {
    // The scan runs at connect, never here (serial-autodetect rules, #659).
    return create_primalucelab_alto_deferred(
        device_number, [alto_index] { return resolve_primalucelab_alto_by_index(alto_index); }, clock);
}

}  // namespace alpacacore::vendor::primalucelab
