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
#include <alpacacore/vendor/primalucelab/primalucelab_giotto_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_giotto_link.h>
#include <alpacacore/version.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "primalucelab_unit.h"

namespace alpacacore::vendor::primalucelab {

namespace {

// The longest fade reported as NotReady. The rig's GIOTTO 150 fades for about 0.5 s (a level change from 10 to 60,
// LIGHT_FADING_TIME 10); a unit still reading "fading" past this is served Ready, so no client waits forever on it.
constexpr auto kFadeLimit = std::chrono::seconds(5);
constexpr const char* kLog = "PrimaLuceLab";

}  // namespace

class PrimaLuceGiottoDriver : public CoverCalibratorDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    PrimaLuceGiottoDriver(int device_number, PrimaLuceConnectionConfig config,
                          util::ConnectionResolver<PrimaLuceConnectionConfig> resolver = {},
                          util::TaskClock& clock = util::default_task_clock())
        : AsyncConnectable("PrimaLuceLab"),
          clock_(clock),
          device_number_(device_number),
          unit_(detail::kGiottoNames, std::move(config), std::move(resolver), clock, [this] { return poll_frame(); }) {
        seams_.connection_spawn.bind_sink(
            [this](util::TestSpawn::Spawn spawn) { set_connection_spawn_for_testing(std::move(spawn)); });
    }

    ~PrimaLuceGiottoDriver() override {
        // Blocks new connection tasks, then joins the in-flight one: first, before members it touches die.
        shutdown_connection();
        // The teardown throws nothing (it stops the poll and closes the port).
        std::lock_guard<std::mutex> transition(transition_mutex_);
        if (unit_.published()) teardown_locked();
    }

    // --- Common Alpaca device interface ---

    int get_device_number() const override { return device_number_; }

    std::string get_name() const override { return unit_.name(); }

    DeviceType get_device_type() const override { return DeviceType::CoverCalibrator; }

    std::string fallback_unique_id() const override { return "PRIMALUCELAB_GIOTTO_" + std::to_string(device_number_); }

    std::string get_description() const override {
        return unit_.description("PrimaLuceLab GIOTTO flat field panel over USB serial");
    }

    std::string get_driver_info() const override { return "AlpacaCore PrimaLuceLab GIOTTO CoverCalibrator Driver"; }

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
            // The light is left as it is: a Disconnect is no command to the panel.
            teardown_locked();
            ALPACA_LOG_INFO(kLog, "GIOTTO disconnected");
            return;
        }
        if (unit_.published()) {
            teardown_locked();  // a lost link: start from a clean driver
        }
        max_brightness_.store(unit_.open().max_brightness);
        unit_.publish();
        ALPACA_LOG_INFO(kLog, "GIOTTO connected");
    }

    // --- Calibrator ---

    // MAX_BRIGHTNESS read at connect: the unit's range, not a polled value.
    int get_max_brightness() const override {
        unit_.ensure_connected();
        return max_brightness_.load();
    }

    // ICoverCalibratorV2: 0 while the light is off. The panel keeps its level while dark; that level is not reported.
    int get_brightness() const override {
        const auto reading = unit_.served();
        return reading.value.light ? reading.value.brightness : 0;
    }

    CalibratorState get_calibrator_state() const override {
        std::optional<Reading> reading;
        try {
            reading = unit_.served();
        } catch (const AlpacaException& e) {
            if (e.error_code() != AlpacaError::DriverException) throw;
            unit_.ensure_connected();         // a fault that became a loss is NotConnected
            return CalibratorState::Unknown;  // faulted: ASCOM's word for "cannot tell" (issue #237)
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (failure_) return CalibratorState::Error;
        }
        if (!reading->value.light) return CalibratorState::Off;
        return in_fade(reading->value) ? CalibratorState::NotReady : CalibratorState::Ready;
    }

    // ICoverCalibratorV2: true while CalibratorState is NotReady, i.e. while the panel fades to a new level. A
    // failed command and a faulted link throw: false would say the light has settled (decision 0030).
    bool get_calibrator_changing() const override {
        const auto reading = unit_.served();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (failure_) {
                throw AlpacaException("PrimaLuceLab GIOTTO calibrator command failed: " + *failure_,
                                      AlpacaError::DriverException);
            }
        }
        return reading.value.light && in_fade(reading.value);
    }

    // Brightness 0 is "on at zero", not off: ICoverCalibratorV2 wants CalibratorState Ready after CalibratorOn(0).
    // A negative level is refused before the connection check; one above MaxBrightness, which only the connected
    // unit knows, after it (driver-lifecycle.instructions.md, ASCOM contract precedence).
    void calibrator_on(int brightness) override {
        if (brightness < 0) {
            throw AlpacaException("Brightness " + std::to_string(brightness) + " is below 0",
                                  AlpacaError::InvalidValue);
        }
        (void)unit_.served();
        const int max = max_brightness_.load();
        if (brightness > max) {
            throw AlpacaException(
                "Brightness " + std::to_string(brightness) + " out of range [0, " + std::to_string(max) + "]",
                AlpacaError::InvalidValue);
        }
        std::lock_guard<std::mutex> command(command_mutex_);
        unit_.ensure_connected();  // a Disconnect that came in meanwhile: send nothing
        // The level first, so the panel never lights at the previous one. A Silent or Unclear answer is no error yet:
        // INDI's LIGHT set reads no reply, and the next poll checks what the panel holds (check_unanswered()).
        const auto level_ack = unit_.link().set_brightness(brightness);
        if (level_ack == PrimaLuceAck::Refused) {
            throw AlpacaException("PrimaLuceLab GIOTTO refused brightness " + std::to_string(brightness),
                                  AlpacaError::DriverException);
        }
        const auto light_ack = unit_.link().set_light(true);
        if (light_ack == PrimaLuceAck::Refused) {
            throw AlpacaException("PrimaLuceLab GIOTTO refused to turn its light on", AlpacaError::DriverException);
        }
        const bool silent = level_ack != PrimaLuceAck::Accepted || light_ack != PrimaLuceAck::Accepted;
        // NotReady from here, before a poll has read the fade: the poll that reads "lighting" ends it. A unit that does
        // not report LIGHT_STATUS is Ready at once, as INDI serves it, but not on a command it did not answer.
        const bool fades = silent || unit_.link().reports_fading();
        const auto now = clock_.now();
        note_command(silent, true, brightness, now);
        unit_.state().write([brightness, fades, now](GiottoStatus& s) {
            s.light = true;
            s.brightness = brightness;
            s.fading = fades;
            s.fading_since = now;
        });
        ALPACA_LOG_INFO(kLog, "GIOTTO light on at " + std::to_string(brightness) + " of " + std::to_string(max));
    }

    void calibrator_off() override {
        (void)unit_.served();
        std::lock_guard<std::mutex> command(command_mutex_);
        unit_.ensure_connected();  // as in calibrator_on()
        const auto light_ack = unit_.link().set_light(false);
        if (light_ack == PrimaLuceAck::Refused) {
            throw AlpacaException("PrimaLuceLab GIOTTO refused to turn its light off", AlpacaError::DriverException);
        }
        note_command(light_ack != PrimaLuceAck::Accepted, false, 0, clock_.now());
        unit_.state().write([](GiottoStatus& s) {
            s.light = false;
            s.fading = false;  // the rig's GIOTTO goes dark at once: LIGHT_STATUS reads "off", no fade
        });
        ALPACA_LOG_INFO(kLog, "GIOTTO light off");
    }

    void set_brightness(int brightness) override { calibrator_on(brightness); }

    // --- Cover: not present (an ALTO is its own device) ---

    CoverState get_cover_state() const override {
        unit_.ensure_connected();
        return CoverState::NotPresent;
    }

    // ICoverCalibratorV2: false when the cover is not present.
    bool get_cover_moving() const override {
        unit_.ensure_connected();
        return false;
    }

    // No cover: connection check first, then MethodNotImplemented (the Gemini Flat Panel's cover, issue #1919).
    void open_cover() override {
        unit_.ensure_connected();
        throw AlpacaException("The GIOTTO has no cover", AlpacaError::MethodNotImplemented);
    }

    void close_cover() override {
        unit_.ensure_connected();
        throw AlpacaException("The GIOTTO has no cover", AlpacaError::MethodNotImplemented);
    }

    void halt_cover() override {
        unit_.ensure_connected();
        throw AlpacaException("The GIOTTO has no cover", AlpacaError::MethodNotImplemented);
    }

    // No per-vendor get_device_state(): the CoverCalibratorDriver base builds it from these getters.

    // The test seams, for giotto_seams_for_testing().
    PrimaLuceGiottoSeams& seams() { return seams_; }

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return unit_.consume_link_lost_at();
    }

private:
    using Reading = util::PolledState<GiottoStatus>::Reading;

    // A CalibratorOn or CalibratorOff the panel left unanswered, until a poll has checked it.
    struct Unanswered {
        bool light;
        int brightness;
        util::TaskClock::clock::time_point at;
    };

    // Caller holds command_mutex_. An accepted command, answered or not, clears the previous failure.
    void note_command(bool silent, bool light, int brightness, util::TaskClock::clock::time_point at) {
        std::lock_guard<std::mutex> lock(mutex_);
        failure_.reset();
        unanswered_.reset();
        if (silent) unanswered_ = Unanswered{light, brightness, at};
    }

    // The first poll asked after an unanswered command says whether the panel took it: LIGHT and BRIGHTNESS read the
    // new values at once, a fade included. A panel that shows something else never got the command, which is then a
    // failed one, kept until the next command or a reconnect. A later change is somebody else's. Runs before the
    // frame is published, so no client reads the panel's own state in between.
    void check_unanswered(const GiottoStatus& s, util::TaskClock::clock::time_point asked_at) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!unanswered_ || asked_at <= unanswered_->at) return;
        const Unanswered command = *unanswered_;
        unanswered_.reset();
        if (s.light == command.light && (!command.light || s.brightness == command.brightness)) return;
        const std::string failure =
            "the panel did not answer " +
            (command.light ? "CalibratorOn " + std::to_string(command.brightness) : "CalibratorOff") +
            (s.light ? " and is lit at " + std::to_string(s.brightness) : " and is off");
        ALPACA_LOG_WARN(kLog, "GIOTTO calibrator command failed: " + failure);
        failure_ = failure;
    }

    // Caller holds transition_mutex_. The unit is unpublished under command_mutex_, so a command in flight commits
    // before the frame is reset, and one that takes the lock later sees the Disconnect and sends nothing.
    void teardown_locked() {
        {
            std::lock_guard<std::mutex> command(command_mutex_);
            unit_.unpublish();
        }
        unit_.close();
        std::lock_guard<std::mutex> lock(mutex_);
        failure_.reset();
        unanswered_.reset();
    }

    GiottoStatus poll_frame() {
        const auto asked_at = clock_.now();
        GiottoStatus s = unit_.link().status();
        if (s.fading) {
            // A fade the held frame already shows (a command's write or an earlier poll) keeps its start, so the
            // limit counts from the first sight of it.
            const auto held = unit_.state().read();
            const bool continues = held && held->value.fading;
            s.fading_since = continues ? held->value.fading_since : clock_.now();
        }
        check_unanswered(s, asked_at);
        return s;
    }

    bool in_fade(const GiottoStatus& s) const { return s.fading && clock_.now() - s.fading_since < kFadeLimit; }

    util::TaskClock& clock_;
    int device_number_;
    PrimaLuceGiottoSeams seams_;  // test seams, bound in the constructor; empty in production
    std::atomic<int> max_brightness_{0};

    // Lock order: transition_mutex_ -> command_mutex_ (an I/O-level lock: the command's wire exchanges and its state
    // commit; teardown_locked() takes it to unpublish the unit) -> mutex_ (short state leaf). Getters take mutex_ only.
    std::mutex transition_mutex_;
    std::mutex command_mutex_;
    mutable std::mutex mutex_;
    std::optional<Unanswered> unanswered_;
    std::optional<std::string> failure_;  // the last command never reached the panel

    // Declared last: its poll touches everything above, and its destructor joins it.
    detail::UnitHolder<GiottoLink, GiottoStatus> unit_;
};

std::unique_ptr<CoverCalibratorDriver> create_primalucelab_giotto(int device_number, const std::string& serial_port,
                                                                  util::TaskClock& clock) {
    return detail::create_unit<PrimaLuceGiottoDriver>(device_number, serial_port, clock);
}

std::unique_ptr<CoverCalibratorDriver> create_primalucelab_giotto_deferred(
    int device_number, util::ConnectionResolver<PrimaLuceConnectionConfig> resolver, util::TaskClock& clock) {
    return detail::create_unit_deferred<PrimaLuceGiottoDriver>(detail::kGiottoNames, device_number, std::move(resolver),
                                                               clock);
}

PrimaLuceGiottoSeams& giotto_seams_for_testing(CoverCalibratorDriver& driver) {
    return dynamic_cast<PrimaLuceGiottoDriver&>(driver).seams();
}

std::optional<util::TaskClock::clock::time_point> consume_primalucelab_giotto_link_lost_at_for_testing(
    CoverCalibratorDriver& driver) {
    return dynamic_cast<PrimaLuceGiottoDriver&>(driver).consume_link_lost_at_for_testing();
}

PrimaLuceConnectionConfig resolve_primalucelab_giotto_by_index(int giotto_index,
                                                               const catalog::AttachedDeviceRoots& roots) {
    return detail::unit_port_by_index(detail::kGiottoNames, enumerate_primalucelab_giotto_ports(roots), giotto_index);
}

std::unique_ptr<CoverCalibratorDriver> create_primalucelab_giotto_by_index(int device_number, int giotto_index,
                                                                           util::TaskClock& clock) {
    // The scan runs at connect, never here (serial-autodetect rules, #659).
    return create_primalucelab_giotto_deferred(
        device_number, [giotto_index] { return resolve_primalucelab_giotto_by_index(giotto_index); }, clock);
}

}  // namespace alpacacore::vendor::primalucelab
