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
#include <alpacacore/util/commanded_value.h>
#include <alpacacore/util/device_location_store.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/gemini/gemini_pdh_protocol_wrapper.h>
#include <alpacacore/vendor/gemini/gemini_pdh_switch_driver.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>

namespace alpacacore::vendor::gemini {

namespace {

// Switch id layout. Outputs first, in the vendor driver's own order (so a
// NINA profile built against the Windows driver maps 1:1), then the
// telemetry the vendor only shows in its sensor pop-up window.
enum PdhSwitchId : std::uint8_t {
    kUsbA = 0,
    kUsbB = 1,
    kUsbC = 2,
    kUsbD = 3,
    kUsbE = 4,
    kUsbF = 5,
    kDc1AlwaysOn = 6,
    kDc2 = 7,
    kDc3 = 8,
    kDc4 = 9,
    kDc5 = 10,
    kDew6Output = 11,
    kDew7Output = 12,
    kDew6Mode = 13,
    kDew7Mode = 14,
    kInputVoltage = 15,
    kOutputCurrent = 16,
    kOutputPower = 17,
    kAmbientTemp = 18,
    kAmbientHumidity = 19,
    kDewPoint = 20,
    kLensTemp = 21,
    kAht20Attached = 22,
    kDs18b20Attached = 23,
    kPdhSwitchCount = 24,
};

// Wire channel (>O<n>#/>C<n>#) for the switchable outputs: USB A-F = 6..11,
// DC1 = 1 (never sent: read-only), DC2-DC5 = 2..5. dispatch_write() calls it for USB A-F and DC2-DC5 only.
int output_channel(int id) {
    if (id >= kUsbA && id <= kUsbF) return 6 + (id - kUsbA);
    return 1 + (id - kDc1AlwaysOn);
}

struct PdhSwitchInfo {
    const char* name;
    const char* description;
    double min;
    double max;  // for the DEW outputs this is the Manual-mode max; see get_max_switch_value()
    double step;
    bool writable;
};

// Sensor ranges are generous bounds so live readings always sit inside
// [Min, Max] (ConformU checks this); an unpowered 0 V rail is in range.
constexpr std::array<PdhSwitchInfo, kPdhSwitchCount> kSwitches{{
    {"USB A", "USB A power (USB 3.2 Gen1)", 0.0, 1.0, 1.0, true},
    {"USB B", "USB B power (USB 3.2 Gen1)", 0.0, 1.0, 1.0, true},
    {"USB C", "USB C power (USB 2.0)", 0.0, 1.0, 1.0, true},
    {"USB D", "USB D power (USB 2.0)", 0.0, 1.0, 1.0, true},
    {"USB E", "USB E power (USB 2.0)", 0.0, 1.0, 1.0, true},
    {"USB F", "USB F power (USB 2.0)", 0.0, 1.0, 1.0, true},
    {"DC1", "12V always-on output with ideal diode (read-only)", 0.0, 1.0, 1.0, false},
    {"DC2", "12V switched output DC2", 0.0, 1.0, 1.0, true},
    {"DC3", "12V switched output DC3", 0.0, 1.0, 1.0, true},
    {"DC4", "12V switched output DC4", 0.0, 1.0, 1.0, true},
    {"DC5", "12V switched output DC5", 0.0, 1.0, 1.0, true},
    {"DEW6", "Dew heater DEW6: PWM % in Manual mode, on/off in Auto or Switch mode", 0.0,
     static_cast<double>(kPdhDewPwmMax), 1.0, true},
    {"DEW7", "Dew heater DEW7: PWM % in Manual mode, on/off in Auto or Switch mode", 0.0,
     static_cast<double>(kPdhDewPwmMax), 1.0, true},
    {"DEW6 Mode", "DEW6 mode: 0 Auto (PID, needs both sensors), 1 Manual, 2 Switch", 0.0, 2.0, 1.0, true},
    {"DEW7 Mode", "DEW7 mode: 0 Auto (PID, needs both sensors), 1 Manual, 2 Switch", 0.0, 2.0, 1.0, true},
    {"Input Voltage", "Total input voltage (V, read-only)", 0.0, 30.0, 0.01, false},
    {"Output Current", "DC12V output current (A, read-only)", 0.0, 30.0, 0.01, false},
    {"Output Power", "DC12V output power (W, read-only)", 0.0, 500.0, 0.01, false},
    {"Ambient Temperature", "AHT20 ambient temperature (degC, read-only)", -273.15, 150.0, 0.01, false},
    {"Ambient Humidity", "AHT20 relative humidity (%, read-only)", 0.0, 100.0, 0.01, false},
    {"Dew Point", "Dew point from the AHT20 readings (degC, read-only)", -273.15, 150.0, 0.01, false},
    {"Lens Temperature", "DS18B20 lens surface temperature (degC, read-only)", -273.15, 150.0, 0.01, false},
    {"AHT20 Sensor", "AHT20 temperature/humidity sensor attached (read-only)", 0.0, 1.0, 1.0, false},
    {"DS18B20 Sensor", "DS18B20 lens temperature probe attached (read-only)", 0.0, 1.0, 1.0, false},
}};

PdhDewMode mode_from_value(double value) {
    switch (static_cast<int>(std::lround(value))) {
        case 0:
            return PdhDewMode::Auto;
        case 2:
            return PdhDewMode::Switch;
        default:
            return PdhDewMode::Manual;
    }
}

}  // namespace

// COMMANDED-VALUE SEMANTICS for the writable switches (WandererBox / ETA
// lesson): set commands are fire-and-forget and the status frame lags a write
// by a poll period, but ConformU reads a value back microseconds after
// writing it -- so a write records the commanded value, which is served until
// a frame that began after the write has landed (util::CommandedValue). From
// then on the hub's own state is served. Read-only telemetry always reports
// the live frame, and a reading the frame does not have raises DriverException.
class GeminiPdhSwitchDriver : public SwitchDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    GeminiPdhSwitchDriver(int device_number, PdhConnectionConfig config, util::TaskClock& clock)
        : AsyncConnectable("Gemini"),
          device_number_(device_number),
          config_(std::move(config)),
          connected_(false),
          protocol_(clock) {
        seams_.connection_spawn.bind_sink(
            [this](util::TestSpawn::Spawn spawn) { set_connection_spawn_for_testing(std::move(spawn)); });
        for (int i = 0; i < kPdhSwitchCount; ++i) {
            switch_names_[static_cast<std::size_t>(i)] = kSwitches[static_cast<std::size_t>(i)].name;
        }
    }

    ~GeminiPdhSwitchDriver() override {
        // Blocks new connection tasks, then joins the in-flight one -- MUST be
        // first, before members the task touches are destroyed (base contract).
        shutdown_connection();
        if (connected_.load()) {
            try {
                protocol_.clear_firmware();  // driver state first, then the close (issue #387)
                connected_.store(false);
                protocol_.disconnect();
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN("Gemini", "Error during power hub destruction: " + std::string(e.what()));
            }
        }
    }

    // --- Common Alpaca device interface ---

    int get_device_number() const override { return device_number_; }

    std::string get_name() const override {
        return protocol_.is_unlisted_model() ? "Gemini Switch" : "Gemini Power & Data Hubs Advanced 3";
    }

    DeviceType get_device_type() const override { return DeviceType::Switch; }

    std::string fallback_unique_id() const override { return "GEMINI_PDH_ADV3_" + std::to_string(device_number_); }

    std::string get_description() const override {
        return "Gemini Power & Data Hubs Advanced 3 Power Box Switch Driver";
    }

    std::string get_driver_info() const override { return "AlpacaCore Gemini Power & Data Hub Switch Driver"; }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    // Firmware ("3.0.8") captured at connect and cleared on disconnect. Web UI only.
    // Never consults connected_: the cache is empty whenever the driver reports
    // disconnected, because both disconnect sites call protocol_.clear_firmware()
    // BEFORE storing connected_ = false. The wrapper's own clear inside
    // protocol_.disconnect() comes only after the reader join, up to 500 ms
    // later, which is why it cannot be the one relied on. A lost link clears the
    // cache before link_alive() turns false (decision 0009, one critical section
    // in the wrapper). The only window is the sub-microsecond one on connect
    // (firmware set before the store(true)).
    std::optional<std::string> get_device_firmware() const override { return protocol_.get_firmware(); }

    int get_interface_version() const override { return 3; }

    // Connected follows the serial link (decision 0009 rule 2): a hangup on the
    // port, or a link fault that has stood for util::kLinkStalenessBound, makes
    // the wrapper release the port and report link_alive() false. Lock-free.
    bool get_connected() const override { return connected_.load() && protocol_.link_alive(); }

    // The latched link fault, or after a loss its reason, kept until the next
    // Connect or Disconnect (decision 0009 rule 5); read under the wrapper's
    // narrow state_mutex_, never the wire.
    std::string get_link_fault() const override {
        const auto fault = protocol_.link_fault();
        return fault ? *fault : std::string{};
    }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return protocol_.consume_link_lost_at();
    }

    // The test seams, for seams_for_testing().
    GeminiPdhSwitchSeams& seams() { return seams_; }

    void set_connected(bool connected) override {
        std::lock_guard<std::mutex> transition(transition_mutex_);
        const bool live = connected_.load() && protocol_.link_alive();
        // Base gates BEFORE the idempotency check (see the WandererBox driver
        // for the race this prevents). The disconnect gate reads the raw flag,
        // so Disconnect over a lost link still runs the teardown (and a
        // Disconnect queued against an in-flight Connect still reaches it);
        // the connect gate reads the link-aware value, so Connect over a lost
        // link reconnects instead of taking the idempotency return (decision
        // 0009 rule 4).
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
                teardown_locked();  // a lost link: drop it before reconnecting (no Disconnect needed first)
            }
            // Resolve auto-detect here (on the background connection thread),
            // not at registration. A local copy keeps config_ as the durable
            // intent so a later reconnect resolves the port again (remembered port first, then the scan).
            PdhConnectionConfig effective = config_;
            bool auto_detected = false;
            if (effective.serial_port.empty() && effective.auto_detect_index >= 0) {
                // The port that worked last time goes first: one handshake instead of the full
                // search, which takes about 8 s on a rig and outlasts a client's connect timeout.
                if (const auto remembered = util::recall_serial_location(
                        util::location_key(get_unique_id(), effective.auto_detect_index), probe_gemini_pdh_port)) {
                    ALPACA_LOG_INFO("Gemini",
                                    "Power & Data Hubs Advanced 3 answered on remembered port " + *remembered);
                    effective.serial_port = *remembered;
                } else {
                    auto ports = enumerate_gemini_pdh_ports();
                    if (ports.empty()) {
                        throw AlpacaException(
                            util::serial_auto_detect_failed_message("Gemini Power & Data Hubs Advanced 3"),
                            AlpacaError::NotConnected);
                    }
                    if (effective.auto_detect_index >= static_cast<int>(ports.size())) {
                        throw AlpacaException("Hub index " + std::to_string(effective.auto_detect_index) +
                                                  " out of range (detected " + std::to_string(ports.size()) + ")",
                                              AlpacaError::NotConnected);
                    }
                    const auto& port = ports[static_cast<std::size_t>(effective.auto_detect_index)];
                    ALPACA_LOG_INFO("Gemini", "Auto-detected Power & Data Hubs Advanced 3 at " + port.port_path);
                    effective.serial_port = port.port_path;
                }
                auto_detected = true;
            }
            // A saved serial entry with no port (#508 item 1) is registered so it stays listed;
            // refuse here, in words an operator can act on, instead of opening "".
            if (effective.serial_port.empty()) {
                throw AlpacaException(
                    "Gemini Power & Data Hubs Advanced 3: portPath is required when connectionType is 'serial' (or use "
                    "'auto').",
                    AlpacaError::NotConnected);
            }
            protocol_.connect(effective);
            // A port that died between the wrapper's connect and here fails this
            // connect: Connected must not go true over a released port. The
            // disconnect() also clears the wrapper's loss reason: a connect that
            // never completed is not a lost session, and the reason reaches the
            // client in this error instead (decision 0009, as the flat panel).
            if (!protocol_.link_alive()) {
                protocol_.clear_firmware();
                protocol_.disconnect();
                throw AlpacaException("Gemini power hub link lost during connect", AlpacaError::NotConnected);
            }
            // Remember the port only after the handshake held: a port the user configured is never stored.
            if (auto_detected) {
                util::DeviceLocationStore::save(util::location_key(get_unique_id(), effective.auto_detect_index),
                                                util::serial_location_for(effective.serial_port));
            }
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                for (auto& c : commanded_) {
                    c.reset();
                }
            }
            connected_.store(true);
            ALPACA_LOG_INFO("Gemini", "Power & Data Hubs Advanced 3 connected");
        } else {
            teardown_locked();
            ALPACA_LOG_INFO("Gemini", "Power & Data Hubs Advanced 3 disconnected");
        }
    }

    // The disconnect body, shared by the explicit disconnect and the
    // lost-link reconnect. Caller holds transition_mutex_.
    void teardown_locked() {
        // Driver state first, SDK close second (driver-lifecycle.instructions.md, issue #387): a
        // throwing close must not leave the driver reporting connected on
        // a closed port. disconnect() cannot throw today; the order is
        // the contract, not the current wrapper's behaviour. The cached
        // firmware goes before the store so the driver is never seen
        // disconnected beside a stale string (the teardown's own clear is
        // behind a reader join of up to 500 ms).
        protocol_.clear_firmware();
        connected_.store(false);
        protocol_.disconnect();  // joins the reader, closes the port, clears a kept loss reason
        std::lock_guard<std::mutex> lock(state_mutex_);
        for (auto& c : commanded_) {
            c.reset();
        }
    }

    // --- Switch interface ---

    int get_max_switch() const override { return kPdhSwitchCount; }

    bool get_can_write(int id) const override {
        validate_switch_id(id);
        ensure_connected();
        return kSwitches[static_cast<std::size_t>(id)].writable;
    }

    bool get_can_async(int id) const override {
        validate_switch_id(id);
        ensure_connected();
        // Commands apply instantly on the controller; nothing to run async.
        return false;
    }

    bool get_switch(int id) const override {
        validate_switch_id(id);
        ensure_connected();
        ensure_link_up();
        return get_switch_value(id) > kSwitches[static_cast<std::size_t>(id)].min;
    }

    void set_switch(int id, bool state) override {
        validate_switch_id(id);
        ensure_connected();
        ensure_link_up();
        // Resolve the (mode-dependent) max under the write lock so the value
        // is computed, validated and sent against one mode.
        std::lock_guard<std::mutex> write_lock(write_mutex_);
        const double max = get_max_switch_value(id);
        set_switch_value_locked(id, state ? max : kSwitches[static_cast<std::size_t>(id)].min, max);
    }

    void set_async(int id, bool /*state*/) override {
        validate_switch_id(id);
        ensure_connected();
        throw AlpacaException("Async switch control not supported", AlpacaError::MethodNotImplemented);
    }

    double get_switch_value(int id) const override {
        validate_switch_id(id);
        ensure_connected();
        // Commanded values are gated too: with the hub unreachable, "what we
        // last asked for" is no more trustworthy than the stale frame (#237).
        ensure_link_up();
        const PdhState frame = protocol_.get_state();
        std::optional<double> value;
        if (id == kDew6Output || id == kDew7Output) {
            value = dew_output_value(id, frame);
        } else {
            value = commanded_value(id, frame);
            if (!value) value = live_value(id, frame);
        }
        if (!value) {
            throw AlpacaException(
                "The power hub reports no " + std::string(kSwitches[static_cast<std::size_t>(id)].name) + " reading",
                AlpacaError::DriverException);
        }
        return *value;
    }

    void set_switch_value(int id, double value) override {
        // InvalidValue precedes the connection check. A DEW output's range in its present mode needs the hub:
        // set_switch_value_locked() checks it.
        validate_switch_id(id);
        validate_value(id, value, kSwitches[static_cast<std::size_t>(id)].max);
        ensure_connected();
        ensure_link_up();
        std::lock_guard<std::mutex> write_lock(write_mutex_);
        set_switch_value_locked(id, value, get_max_switch_value(id));
    }

    void set_async_value(int id, double /*value*/) override {
        validate_switch_id(id);
        ensure_connected();
        throw AlpacaException("Async switch control not supported", AlpacaError::MethodNotImplemented);
    }

    bool get_state_change_complete(int id) const override {
        validate_switch_id(id);
        ensure_connected();
        return true;
    }

    std::string get_switch_name(int id) const override {
        validate_switch_id(id);
        ensure_connected();
        std::lock_guard<std::mutex> lock(names_mutex_);
        return switch_names_[static_cast<std::size_t>(id)];
    }

    void set_switch_name(int id, const std::string& name) override {
        validate_switch_id(id);
        ensure_connected();
        std::lock_guard<std::mutex> lock(names_mutex_);
        switch_names_[static_cast<std::size_t>(id)] = name;
    }

    std::string get_switch_description(int id) const override {
        validate_switch_id(id);
        ensure_connected();
        return kSwitches[static_cast<std::size_t>(id)].description;
    }

    double get_min_switch_value(int id) const override {
        validate_switch_id(id);
        ensure_connected();
        return kSwitches[static_cast<std::size_t>(id)].min;
    }

    // Vendor parity: a DEW output is a 0-100 % PWM in Manual mode but a plain
    // 0/1 on/off in Auto or Switch mode, so its Max follows the channel's
    // effective mode (see effective_dew_mode()).
    double get_max_switch_value(int id) const override {
        validate_switch_id(id);
        ensure_connected();
        if (id == kDew6Output || id == kDew7Output) {
            ensure_link_up();  // mode-dependent: needs a trustworthy frame
            return effective_dew_mode(id, protocol_.get_state()) == PdhDewMode::Manual
                       ? static_cast<double>(kPdhDewPwmMax)
                       : 1.0;
        }
        return kSwitches[static_cast<std::size_t>(id)].max;
    }

    double get_switch_step(int id) const override {
        validate_switch_id(id);
        ensure_connected();
        return kSwitches[static_cast<std::size_t>(id)].step;
    }

private:
    // NotConnected while disconnected and once the link is lost (decision 0009
    // rule 3), before any fault check; lock-free, so a getter never waits.
    void ensure_connected() const {
        if (!connected_.load()) {
            throw AlpacaException("Gemini power hub not connected", AlpacaError::NotConnected);
        }
        if (!protocol_.link_alive()) {
            throw AlpacaException("Gemini power hub link lost; Connect again once the hub is back",
                                  AlpacaError::NotConnected);
        }
    }

    // Issue #237: reads are served from the reader thread's cache, so a dead
    // serial link would otherwise be invisible to every reader while writes
    // fail with EIO. Once the wrapper latches a link fault, every value read
    // and write throws (iOptron "communications compromised" convention,
    // DriverException rather than NotConnected because Connected is still
    // true) until status frames resume; a fault that stands for
    // util::kLinkStalenessBound loses the link, and ensure_connected() answers
    // NotConnected first. Static metadata (names, descriptions,
    // ranges, CanWrite) keeps answering: it does not depend on the hub.
    void ensure_link_up() const {
        if (const auto fault = protocol_.link_fault()) {
            // A loss latched since the caller's ensure_connected() is NotConnected, not a fault (#2451).
            ensure_connected();
            throw AlpacaException("Gemini power hub communications compromised: " + *fault,
                                  AlpacaError::DriverException);
        }
    }

    void validate_switch_id(int id) const {
        if (id < 0 || id >= kPdhSwitchCount) {
            throw AlpacaException("Switch ID out of range", AlpacaError::InvalidValue);
        }
    }

    // What a client last wrote to @p id, while it still stands beside @p frame.
    std::optional<double> commanded_value(int id, const PdhState& frame) const {
        std::lock_guard<std::mutex> lock(state_mutex_);
        return commanded_value_locked(id, frame);
    }

    // Caller holds state_mutex_.
    std::optional<double> commanded_value_locked(int id, const PdhState& frame) const {
        const auto& commanded = commanded_[static_cast<std::size_t>(id)];
        if (commanded && commanded->stands(frame.frame_number)) return commanded->value;
        return std::nullopt;
    }

    // The mode of a DEW channel, named by its output or its mode switch: the one just commanded, else the frame's.
    PdhDewMode effective_dew_mode(int id, const PdhState& frame) const {
        std::lock_guard<std::mutex> lock(state_mutex_);
        return effective_dew_mode_locked(id, frame);
    }

    // Caller holds state_mutex_.
    PdhDewMode effective_dew_mode_locked(int id, const PdhState& frame) const {
        const bool dew6 = id == kDew6Output || id == kDew6Mode;
        if (const auto mode = commanded_value_locked(dew6 ? kDew6Mode : kDew7Mode, frame)) {
            return mode_from_value(*mode);
        }
        return dew6 ? frame.dew6.mode : frame.dew7.mode;
    }

    // A DEW output in the scale of its effective mode: a value written in the other scale is not served, also when the
    // hub changed the mode itself. The mode and the written value are read under one lock, so a mode write beside this
    // read never pairs the old mode with the dropped value.
    double dew_output_value(int id, const PdhState& frame) const {
        std::lock_guard<std::mutex> lock(state_mutex_);
        const bool manual = effective_dew_mode_locked(id, frame) == PdhDewMode::Manual;
        const auto commanded = commanded_value_locked(id, frame);
        if (commanded && dew_in_percent_[static_cast<std::size_t>(id - kDew6Output)] == manual) return *commanded;
        const PdhDewChannel& channel = id == kDew6Output ? frame.dew6 : frame.dew7;
        if (manual) return static_cast<double>(channel.manual_pwm);
        return channel.enabled ? 1.0 : 0.0;
    }

    // Read a switch value from the live status frame.
    // Empty when the frame has no reading for it. The DEW outputs go through dew_output_value().
    static std::optional<double> live_value(int id, const PdhState& s) {
        switch (id) {
            case kUsbA:
            case kUsbB:
            case kUsbC:
            case kUsbD:
            case kUsbE:
            case kUsbF:
                return s.usb[static_cast<std::size_t>(id - kUsbA)] ? 1.0 : 0.0;
            case kDc1AlwaysOn:
                return 1.0;  // always-on rail -- on whenever the hub is powered
            case kDc2:
            case kDc3:
            case kDc4:
            case kDc5:
                return s.dc[static_cast<std::size_t>(id - kDc2)] ? 1.0 : 0.0;
            case kDew6Mode:
                return static_cast<double>(static_cast<int>(s.dew6.mode));
            case kDew7Mode:
                return static_cast<double>(static_cast<int>(s.dew7.mode));
            case kInputVoltage:
                return s.input_voltage;
            case kOutputCurrent:
                return s.output_current;
            case kOutputPower:
                return s.output_power;
            case kAmbientTemp:
                return s.ambient_temp;
            case kAmbientHumidity:
                return s.humidity;
            case kDewPoint:
                return s.dew_point;
            case kLensTemp:
                return s.lens_temp;
            case kAht20Attached:
                return s.aht20_attached ? 1.0 : 0.0;
            default:  // kDs18b20Attached, the last id: validate_switch_id gates ids
                return s.ds18b20_attached ? 1.0 : 0.0;
        }
    }

    static void validate_value(int id, double value, double max) {
        const double min = kSwitches[static_cast<std::size_t>(id)].min;
        if (!std::isfinite(value)) {
            throw AlpacaException("Switch value must be a finite number", AlpacaError::InvalidValue);
        }
        if (value < min || value > max) {
            throw AlpacaException(
                "Switch value out of range [" + std::to_string(min) + ", " + std::to_string(max) + "]",
                AlpacaError::InvalidValue);
        }
    }

    // Validate, quantise, send and record one write. Caller holds write_mutex_,
    // so the DEW outputs' mode-dependent max (effective_dew_mode()) cannot
    // change between the range check and the commanded-value record: a
    // concurrent write to the matching mode switch waits for this one to
    // finish (PR #236 review). @p max is get_max_switch_value(), read once per
    // write: a frame landing meanwhile can change a DEW output's mode.
    void set_switch_value_locked(int id, double value, double max) {
        const auto& info = kSwitches[static_cast<std::size_t>(id)];
        if (!info.writable) {
            throw AlpacaException("Switch " + std::to_string(id) + " is read-only", AlpacaError::NotImplemented);
        }
        validate_value(id, value, max);
        // Quantise to the switch step BEFORE commanding and recording, so the
        // reported value is exactly what went on the wire.
        const double quantised =
            std::clamp(info.min + std::round((value - info.min) / info.step) * info.step, info.min, max);
        const bool mode_changes = (id == kDew6Mode || id == kDew7Mode) &&
                                  mode_from_value(quantised) != effective_dew_mode(id, protocol_.get_state());
        dispatch_write(id, quantised, max);
        // Read before this write asks for a frame of its own: the frames still due are the ones asked for earlier.
        const PdhState sent = protocol_.get_state();
        const auto until = util::CommandedValue::first_frame_after(sent.frame_number, sent.frames_due);
        request_fresh_frame();
        std::lock_guard<std::mutex> lock(state_mutex_);
        commanded_[static_cast<std::size_t>(id)] = util::CommandedValue{quantised, until};
        if (id == kDew6Output || id == kDew7Output) {
            dew_in_percent_[static_cast<std::size_t>(id - kDew6Output)] = max > 1.0;
        }
        // The output value written in the old mode is the old mode's.
        if (mode_changes) commanded_[id == kDew6Mode ? kDew6Output : kDew7Output].reset();
    }

    // Send the command for a validated, quantised write.
    void dispatch_write(int id, double value, double max) {
        const bool on = value > kSwitches[static_cast<std::size_t>(id)].min;
        switch (id) {
            case kUsbA:
            case kUsbB:
            case kUsbC:
            case kUsbD:
            case kUsbE:
            case kUsbF:
            case kDc2:
            case kDc3:
            case kDc4:
            case kDc5:
                protocol_.set_output(output_channel(id), on);
                break;
            case kDew6Output:
            case kDew7Output: {
                const int channel = (id == kDew6Output) ? kPdhDewChannelFirst : kPdhDewChannelLast;
                if (max > 1.0) {  // Manual mode: a PWM percent
                    protocol_.set_dew_manual_pwm(channel, static_cast<int>(std::lround(value)));
                } else {
                    protocol_.set_dew_enabled(channel, on);
                }
                break;
            }
            default: {
                // kDew6Mode, kDew7Mode: the only other writable ids (set_switch_value_locked refuses read-only ones).
                const int channel = (id == kDew6Mode) ? kPdhDewChannelFirst : kPdhDewChannelLast;
                const PdhDewMode mode = mode_from_value(value);
                if (mode == PdhDewMode::Auto) {
                    const PdhState s = protocol_.get_state();
                    if (!s.aht20_attached || !s.ds18b20_attached) {
                        // Auto (PID) needs both the ambient and the lens
                        // sensor. Warn, don't refuse: the mode switch reports
                        // the mode the hub's next frames say it runs.
                        ALPACA_LOG_WARN("Gemini", "DEW" + std::to_string(channel) +
                                                      " Auto mode requested without both the AHT20 and DS18B20 "
                                                      "sensors attached; the hub may run Manual instead");
                    }
                }
                protocol_.set_dew_mode(channel, mode);
                break;
            }
        }
    }

    void request_fresh_frame() {
        // Pull a fresh frame right after the write so the next status read
        // reflects the new state sooner than the periodic poll would.
        try {
            protocol_.request_status();
        } catch (const std::exception& e) {
            ALPACA_LOG_DEBUG("Gemini", "Power hub post-write status request failed: " + std::string(e.what()));
        }
    }

    int device_number_;
    GeminiPdhSwitchSeams seams_;  // test seams, bound in the constructor; empty in production
    PdhConnectionConfig config_;
    std::atomic<bool> connected_;
    GeminiPdhProtocolWrapper protocol_;

    mutable std::mutex names_mutex_;  // guards switch_names_
    std::array<std::string, kPdhSwitchCount> switch_names_;

    // Serializes every writable-switch write (validate + send + record) so a
    // DEW value and the mode it was validated against can never disagree.
    // Never taken by readers, so the FAST-target read path is unaffected.
    std::mutex write_mutex_;

    mutable std::mutex state_mutex_;  // guards commanded_, dew_in_percent_
    // Per-switch commanded value (writable switches only): the last write of
    // the session, served while it stands (util::CommandedValue).
    std::array<std::optional<util::CommandedValue>, kPdhSwitchCount> commanded_;
    // Whether the commanded DEW6 and DEW7 output is a PWM percent (written in Manual mode) or an on/off value.
    std::array<bool, 2> dew_in_percent_{};

    std::mutex transition_mutex_;  // serializes set_connected() transitions
};

std::unique_ptr<SwitchDriver> create_gemini_pdh_switch(int device_number, const std::string& serial_port, int baud_rate,
                                                       util::TaskClock& clock) {
    PdhConnectionConfig config;
    config.serial_port = serial_port;
    config.baud_rate = baud_rate;
    return std::make_unique<GeminiPdhSwitchDriver>(device_number, std::move(config), clock);
}

std::unique_ptr<SwitchDriver> create_gemini_pdh_switch_by_index(int device_number, int hub_index,
                                                                util::TaskClock& clock) {
    // Defer the (blocking) port scan to connect time, which runs on the driver's
    // background connection thread -- never on the HTTP registration thread.
    PdhConnectionConfig config;
    config.auto_detect_index = hub_index;
    return std::make_unique<GeminiPdhSwitchDriver>(device_number, std::move(config), clock);
}

std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(SwitchDriver& driver) {
    return dynamic_cast<GeminiPdhSwitchDriver&>(driver).consume_link_lost_at_for_testing();
}

GeminiPdhSwitchSeams& seams_for_testing(SwitchDriver& driver) {
    return dynamic_cast<GeminiPdhSwitchDriver&>(driver).seams();
}

}  // namespace alpacacore::vendor::gemini
