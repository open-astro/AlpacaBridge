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

namespace alpacacore::vendor::primalucelab {

namespace {

// Two exchanges a poll (LIGHT with BRIGHTNESS in one request, then LIGHT_STATUS; ~30 ms each on the rig).
constexpr auto kStatePollPeriod = std::chrono::milliseconds(500);
// The longest fade reported as NotReady. The rig's GIOTTO 150 fades for about 0.5 s (a level change from 10 to 60,
// LIGHT_FADING_TIME 10); a unit still reading "fading" past this is served Ready, so no client waits forever on it.
constexpr auto kFadeLimit = std::chrono::seconds(5);
constexpr int kFaultThreshold = 3;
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

    ~PrimaLuceGiottoDriver() override {
        // Blocks new connection tasks, then joins the in-flight one: first, before members it touches die.
        shutdown_connection();
        state_.stop_and_join();
        // The teardown throws nothing (it stops the poll and closes the port).
        std::lock_guard<std::mutex> transition(transition_mutex_);
        if (connected_.load()) teardown_locked();
    }

    // --- Common Alpaca device interface ---

    int get_device_number() const override { return device_number_; }

    // Decision 0024: the brand and the product until a MODNAME reply has named the model.
    std::string get_name() const override {
        std::lock_guard<std::mutex> lock(identity_mutex_);
        return info_.modname.empty() ? std::string("PrimaLuceLab GIOTTO")
                                     : util::branded_name("PrimaLuceLab", info_.modname);
    }

    DeviceType get_device_type() const override { return DeviceType::CoverCalibrator; }

    std::string fallback_unique_id() const override { return "PRIMALUCELAB_GIOTTO_" + std::to_string(device_number_); }

    std::string get_description() const override {
        std::lock_guard<std::mutex> lock(identity_mutex_);
        std::string d = "PrimaLuceLab GIOTTO flat field panel over USB serial";
        if (!port_.empty()) d += " on " + port_;
        if (!info_.serial.empty()) d += ", SN " + info_.serial;
        return d;
    }

    std::string get_driver_info() const override { return "AlpacaCore PrimaLuceLab GIOTTO CoverCalibrator Driver"; }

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
            // The light is left as it is: a Disconnect is no command to the panel.
            teardown_locked();
            ALPACA_LOG_INFO(kLog, "GIOTTO disconnected");
            return;
        }
        if (connected_.load()) {
            teardown_locked();  // a lost link: start from a clean driver
        }
        (void)link_lost_at_.consume();  // the relink consumes the loss stamp (decision 0009 rule 3)
        GiottoInfo info;
        std::string port;
        util::connect_resolved(
            config_, resolved_, resolver_,
            [this, &info, &port](const PrimaLuceConnectionConfig& cfg) {
                if (cfg.serial_port.empty()) {
                    throw AlpacaException("PrimaLuceLab GIOTTO: set portPath, or choose auto-detect with an index",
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
        max_brightness_.store(info.max_brightness);
        state_.reset();
        if (!state_.start()) {
            const bool lost = !link_.link_alive();
            state_.stop_and_join();
            state_.reset();
            link_.disconnect();
            throw AlpacaException(lost ? "PrimaLuceLab GIOTTO link lost during connect"
                                       : "PrimaLuceLab GIOTTO did not answer the first status poll",
                                  lost ? AlpacaError::NotConnected : AlpacaError::DriverException);
        }
        connected_.store(true);
        ALPACA_LOG_INFO(kLog, "GIOTTO connected");
    }

    // --- Calibrator ---

    // MAX_BRIGHTNESS read at connect: the unit's range, not a polled value.
    int get_max_brightness() const override {
        ensure_connected();
        return max_brightness_.load();
    }

    // ICoverCalibratorV2: 0 while the light is off. The panel keeps its level while dark; that level is not reported.
    int get_brightness() const override {
        const auto reading = served();
        return reading.value.light ? reading.value.brightness : 0;
    }

    CalibratorState get_calibrator_state() const override {
        std::optional<Reading> reading;
        try {
            reading = served();
        } catch (const AlpacaException& e) {
            if (e.error_code() != AlpacaError::DriverException) throw;
            ensure_connected();               // a fault that became a loss is NotConnected
            return CalibratorState::Unknown;  // faulted: ASCOM's word for "cannot tell" (issue #237)
        }
        if (!reading->value.light) return CalibratorState::Off;
        return in_fade(reading->value) ? CalibratorState::NotReady : CalibratorState::Ready;
    }

    // ICoverCalibratorV2: true while CalibratorState is NotReady, i.e. while the panel fades to a new level. A
    // faulted frame is not a fade (CalibratorState Unknown).
    bool get_calibrator_changing() const override {
        try {
            const auto reading = served();
            return reading.value.light && in_fade(reading.value);
        } catch (const AlpacaException& e) {
            if (e.error_code() != AlpacaError::DriverException) throw;
            ensure_connected();
            return false;
        }
    }

    // Brightness 0 is "on at zero", not off: ICoverCalibratorV2 wants CalibratorState Ready after CalibratorOn(0).
    // A negative level is refused before the connection check; one above MaxBrightness, which only the connected
    // unit knows, after it (driver-lifecycle.instructions.md, ASCOM contract precedence).
    void calibrator_on(int brightness) override {
        if (brightness < 0) {
            throw AlpacaException("Brightness " + std::to_string(brightness) + " is below 0",
                                  AlpacaError::InvalidValue);
        }
        (void)served();
        const int max = max_brightness_.load();
        if (brightness > max) {
            throw AlpacaException(
                "Brightness " + std::to_string(brightness) + " out of range [0, " + std::to_string(max) + "]",
                AlpacaError::InvalidValue);
        }
        std::lock_guard<std::mutex> command(command_mutex_);
        // The level first, so the panel never lights at the previous one. A Silent answer is no error: INDI's LIGHT
        // set reads no reply, and the next poll reads what the panel holds.
        if (link_.set_brightness(brightness) == PrimaLuceAck::Refused) {
            throw AlpacaException("PrimaLuceLab GIOTTO refused brightness " + std::to_string(brightness),
                                  AlpacaError::DriverException);
        }
        if (link_.set_light(true) == PrimaLuceAck::Refused) {
            throw AlpacaException("PrimaLuceLab GIOTTO refused to turn its light on", AlpacaError::DriverException);
        }
        // NotReady from here, before a poll has read the fade: the poll that reads "lighting" ends it. A unit that does
        // not report LIGHT_STATUS is Ready at once, as INDI serves it.
        const bool fades = link_.reports_fading();
        const auto now = clock_.now();
        if (!connected_.load()) return;  // a Disconnect that came in meanwhile reset the frame: write nothing into it
        state_.write([brightness, fades, now](GiottoStatus& s) {
            s.light = true;
            s.brightness = brightness;
            s.fading = fades;
            s.fading_since = now;
        });
        ALPACA_LOG_INFO(kLog, "GIOTTO light on at " + std::to_string(brightness) + " of " + std::to_string(max));
    }

    void calibrator_off() override {
        (void)served();
        std::lock_guard<std::mutex> command(command_mutex_);
        if (link_.set_light(false) == PrimaLuceAck::Refused) {
            throw AlpacaException("PrimaLuceLab GIOTTO refused to turn its light off", AlpacaError::DriverException);
        }
        if (!connected_.load()) return;  // as in calibrator_on()
        state_.write([](GiottoStatus& s) {
            s.light = false;
            s.fading = false;  // the rig's GIOTTO goes dark at once: LIGHT_STATUS reads "off", no fade
        });
        ALPACA_LOG_INFO(kLog, "GIOTTO light off");
    }

    void set_brightness(int brightness) override { calibrator_on(brightness); }

    // --- Cover: not present (an ALTO is its own device) ---

    CoverState get_cover_state() const override {
        ensure_connected();
        return CoverState::NotPresent;
    }

    // ICoverCalibratorV2: false when the cover is not present.
    bool get_cover_moving() const override {
        ensure_connected();
        return false;
    }

    // No cover: connection check first, then MethodNotImplemented (the Gemini Flat Panel's cover, issue #1919).
    void open_cover() override {
        ensure_connected();
        throw AlpacaException("The GIOTTO has no cover", AlpacaError::MethodNotImplemented);
    }

    void close_cover() override {
        ensure_connected();
        throw AlpacaException("The GIOTTO has no cover", AlpacaError::MethodNotImplemented);
    }

    void halt_cover() override {
        ensure_connected();
        throw AlpacaException("The GIOTTO has no cover", AlpacaError::MethodNotImplemented);
    }

    // No per-vendor get_device_state(): the CoverCalibratorDriver base builds it from these getters.

    void set_connect_task_spawn_for_testing(std::function<std::thread(std::function<void()>)> spawn) {
        AsyncConnectable::set_connection_spawn_for_testing(std::move(spawn));
    }

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return link_lost_at_.consume();
    }

private:
    using Reading = util::StateSnapshot<GiottoStatus>::Reading;

    static util::PolledState<GiottoStatus>::Config poll_config() {
        return {kStatePollPeriod, kFaultThreshold, 2 * kStatePollPeriod, "PrimaLuceLab GIOTTO"};
    }

    // Caller holds transition_mutex_. connected_ turns false under command_mutex_, so a command in flight either
    // commits before the frame is reset or sees the Disconnect and commits nothing.
    void teardown_locked() {
        {
            std::lock_guard<std::mutex> command(command_mutex_);
            connected_.store(false);
        }
        state_.stop_and_join();
        state_.reset();
        link_.disconnect();
    }

    GiottoStatus probe() {
        // An exchange that saw the port gone throws NotConnected and leaves the link's loss verdict set.
        try {
            GiottoStatus s = link_.status();
            if (s.fading) {
                // A fade the held frame already shows (a command's write or an earlier poll) keeps its start, so the
                // limit counts from the first sight of it.
                const auto held = state_.read();
                const bool continues = held && held->value.fading;
                s.fading_since = continues ? held->value.fading_since : clock_.now();
            }
            return s;
        } catch (...) {
            if (!link_.link_alive()) {
                link_lost_at_.note(clock_.now());
                state_.lose_link();
            }
            throw;
        }
    }

    bool link_up() const { return link_.link_alive() && !state_.link_lost(); }

    bool in_fade(const GiottoStatus& s) const { return s.fading && clock_.now() - s.fading_since < kFadeLimit; }

    void ensure_connected() const {
        if (!connected_.load()) {
            throw AlpacaException("PrimaLuceLab GIOTTO not connected", AlpacaError::NotConnected);
        }
        if (!link_up()) {
            throw AlpacaException("PrimaLuceLab GIOTTO link lost; set Connected false then true to reconnect",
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
    std::atomic<int> max_brightness_{0};
    // mutable: link_alive() and link_fault() are const; the link's own state is lock-free or under its own locks.
    mutable GiottoLink link_;

    // Lock order: transition_mutex_ -> command_mutex_ (an I/O-level lock: the command's wire exchanges and its state
    // commit; teardown_locked() takes it to turn connected_ false). Getters take neither.
    std::mutex transition_mutex_;
    std::mutex command_mutex_;

    mutable std::mutex identity_mutex_;  // leaf
    GiottoInfo info_;
    std::string port_;

    // Declared last: the poll body touches everything above, so the module (whose destructor joins) goes first.
    util::LinkLostStamp link_lost_at_;  // decision 0009 rule 3; consumed by the next Connect. Outlives state_'s poll
    util::OperationGeneration state_poll_generation_;
    util::PolledState<GiottoStatus> state_;
};

std::unique_ptr<CoverCalibratorDriver> create_primalucelab_giotto(int device_number, const std::string& serial_port,
                                                                  util::TaskClock& clock) {
    PrimaLuceConnectionConfig config;
    config.serial_port = serial_port;
    return std::make_unique<PrimaLuceGiottoDriver>(device_number, std::move(config),
                                                   util::ConnectionResolver<PrimaLuceConnectionConfig>{}, clock);
}

std::unique_ptr<CoverCalibratorDriver> create_primalucelab_giotto_deferred(
    int device_number, util::ConnectionResolver<PrimaLuceConnectionConfig> resolver, util::TaskClock& clock) {
    if (!resolver) {
        throw AlpacaException("PrimaLuceLab GIOTTO: a connection resolver is required", AlpacaError::InvalidValue);
    }
    return std::make_unique<PrimaLuceGiottoDriver>(device_number, PrimaLuceConnectionConfig{}, std::move(resolver),
                                                   clock);
}

void set_giotto_connection_spawn_for_testing(CoverCalibratorDriver& driver,
                                             std::function<std::thread(std::function<void()>)> spawn) {
    if (auto* giotto = dynamic_cast<PrimaLuceGiottoDriver*>(&driver)) {
        giotto->set_connect_task_spawn_for_testing(std::move(spawn));
    }
}

std::optional<util::TaskClock::clock::time_point> consume_primalucelab_giotto_link_lost_at_for_testing(
    CoverCalibratorDriver& driver) {
    return dynamic_cast<PrimaLuceGiottoDriver&>(driver).consume_link_lost_at_for_testing();
}

PrimaLuceConnectionConfig resolve_primalucelab_giotto_by_index(int giotto_index,
                                                               const catalog::AttachedDeviceRoots& roots) {
    const auto ports = enumerate_primalucelab_giotto_ports(roots);
    if (ports.empty()) {
        throw AlpacaException(util::serial_auto_detect_failed_message("PrimaLuceLab GIOTTO"),
                              AlpacaError::NotConnected);
    }
    if (giotto_index < 0 || giotto_index >= static_cast<int>(ports.size())) {
        throw AlpacaException("GIOTTO index " + std::to_string(giotto_index) + " out of range (detected " +
                                  std::to_string(ports.size()) + ")",
                              AlpacaError::InvalidValue);
    }
    PrimaLuceConnectionConfig config;
    config.serial_port = ports[static_cast<std::size_t>(giotto_index)].port_path;
    ALPACA_LOG_INFO(kLog, "Auto-detected GIOTTO at " + config.serial_port);
    return config;
}

std::unique_ptr<CoverCalibratorDriver> create_primalucelab_giotto_by_index(int device_number, int giotto_index,
                                                                           util::TaskClock& clock) {
    // The scan runs at connect, never here (serial-autodetect rules, #659).
    return create_primalucelab_giotto_deferred(
        device_number, [giotto_index] { return resolve_primalucelab_giotto_by_index(giotto_index); }, clock);
}

}  // namespace alpacacore::vendor::primalucelab
