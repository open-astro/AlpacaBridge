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

// Celestron Smart DewHeater Controller 2x on its own USB port. The controller answers AUX frames from source 0x21
// as device 0xBB (identity: 0xFE version, 0x05 model) and 0x17 (its three ports: heater 1, heater 2, 12 V), over
// the framing and serial transport of the CGX direct-USB mount (CelestronCgxProtocol). Payload layouts live in
// celestron_dew_heater_protocol.h; all were verified on a real controller.
//
// The controller runs its own heater loops: this driver never sends a set command on connect, link loss or (apart
// from the Regulate exception below) disconnect or destruction, and never sends the factory-reset, fuse-reset,
// power-enable, current-limit, LED or self-heater commands at all. A write is one exchange (two for aggression 0:
// auto 0 alone keeps heating, so it is followed by manual level 0), and a write that timed out is never resent,
// except that idempotent manual-0 follow-up, which gets one retry so an "off" never stays in auto 0. Writes and
// the state poll share one command lock, so a poll exchange never lands between the two halves of an aggression-0
// write.
//
// Regulate (ids 16 and 18) is AlpacaBridge's own opt-in dew-point regulation, off at every connect. Turning it on
// captures the heater's setting from the served frame and sends nothing; turning it off sends that setting back.
// While it is on, each state poll ends by setting that heater's Manual level to hold the ring Dew Margin above the
// dew point, and falls back to the captured setting while the ring, the ambient sensor or the poll itself fails. A
// client that never turns it on sees the driver described above.
// The one exception to "no set command on disconnect": a clean Disconnect or destruction, on a live link, first sends
// each heater that has Regulate on its captured setting; a lost link sends nothing.

#include <alpacacore/async_connectable.h>
#include <alpacacore/util/async_operation.h>
#include <alpacacore/util/auto_detect.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/polled_state.h>
#include <alpacacore/util/serial_port_registry.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/vendor/celestron/celestron_cgx_protocol_wrapper.h>
#include <alpacacore/vendor/celestron/celestron_dew_heater_protocol.h>
#include <alpacacore/vendor/celestron/celestron_dew_heater_scan.h>
#include <alpacacore/vendor/celestron/celestron_dew_heater_switch_driver.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace alpacacore::vendor::celestron {

namespace {

namespace dew = alpacacore::vendor::celestron::dew;

constexpr const char* kTag = "Celestron dew heater";
constexpr const char* kProduct = "Celestron Smart DewHeater Controller";

constexpr auto kExchangeTimeout = std::chrono::milliseconds(500);
// One poll is five short exchanges; the controller's readings change slowly, so a 2 s period leaves the wire free
// for writes. The freshness bound is two periods; the fault latch and the link-loss rule live in util::PolledState.
constexpr auto kStatePollPeriod = std::chrono::seconds(2);
constexpr int kFaultThreshold = 3;
constexpr auto kStateMaxAge = 2 * kStatePollPeriod;

// The 2x layout: GET_NUMBER_OF_PORTS and the GET_PORT_INFO type/number byte of each port index.
constexpr std::array<std::uint8_t, 3> kPortLayout{0x01, 0x02, 0x11};
constexpr std::uint8_t kPowerPortIndex = 2;
constexpr int kHeaterCount = 2;
constexpr int kSwitchesPerHeater = 5;

constexpr double kNoTemperature = -127.0;  // inside the driver only: no reading, never served

enum SwitchId : std::uint8_t {
    kHeaterPower = 0,  // per heater: id = heater * 5 + field
    kHeaterAggression = 1,
    kHeaterMode = 2,
    kHeaterOutput = 3,
    kHeaterRing = 4,
    k12VOutput = 10,
    kAmbient = 11,
    kHumidity = 12,
    kDewPoint = 13,
    kInputVoltage = 14,
    kInputCurrent = 15,
    kRegulate1 = 16,  // per heater: Regulate = 16 + 2 * heater, Dew Margin = 17 + 2 * heater
    kMargin1 = 17,
    kRegulate2 = 18,
    kMargin2 = 19,
    kSwitchCount = 20,
};

constexpr double kDefaultMarginC = 3.0;

// The regulator: a PI controller on the ring temperature error (target - ring, degC) whose output is the heater's
// Manual level in percent, run once per state poll. Seeded from the indoor step test on the EdgeHD ring (2026-12-03,
// Planning/Step Test 2026-12.md): 0.184 W per percent and 1.65 degC/W give a plant gain of 0.30 degC per percent,
// with two lags, 44 % at tau 20 s (the ring) and 56 % at tau 325 s (the corrector it is clamped to).
// - Kp 8 %/degC: a 1 degC error moves the ring's eventual temperature by about 2.4 degC (0.30 x 8), enough to close
//   the fast lag in under a minute without the slow lag driving an oscillation. On the step-test model it settles
//   inside +/-1 degC within about 6 minutes from 5 degC cold, and stays there with the plant gain halved or doubled
//   or the slow tau doubled.
// - Ti 300 s: the slow lag's time constant, so the integral takes over the slow drift the proportional part cannot
//   hold, at the rate the corrector actually warms.
// - Deadband +/-0.5 degC: inside it the level is held (and the integral back-calculated to that level, so leaving the
//   band does not jump), so a settled ring sends no writes at all instead of dithering by 1 % every poll.
// - Anti-windup: the integral does not grow while the output is saturated at 0 or 100 % in the direction of the
//   error, and stays within 0 to 100 %, so a long cold start does not overshoot when the ring arrives.
// - A ring 5 degC or more above its target gets level 0 and an empty integral, whatever the controller says.
constexpr double kRegulatorKp = 8.0;     // % per degC
constexpr double kRegulatorTiS = 300.0;  // s
constexpr double kRegulatorDeadbandC = 0.5;
constexpr double kRegulatorOffAboveC = 5.0;
constexpr double kRegulatorDtS = std::chrono::duration<double>(kStatePollPeriod).count();
// Inputs are implausible (regulation pauses) when the reported dew point is more than this above ambient.
constexpr double kDewPointAboveAmbientC = 1.0;

bool is_regulation(int id) { return id >= kRegulate1; }
bool is_margin(int id) { return is_regulation(id) && (id - kRegulate1) % 2 == 1; }
int regulation_heater(int id) { return (id - kRegulate1) / 2; }

struct SwitchInfo {
    const char* name;
    const char* description;
    double min;
    double max;
    double step;
    bool writable;
    bool temperature;  // no reading when out of range, not clamped
};

constexpr const char* kPowerDescription = "Manual power (%); while regulating, sets the Manual level to return to";
constexpr const char* kAggressionDescription = "Celestron Auto aggression (1-10, 0 = off); a write turns Regulate off";
constexpr const char* kOutputDescription = "Power draw now (W, read-only)";
constexpr const char* kRegulateDescription =
    "AlpacaBridge regulation: holds the ring Dew Margin above the dew point (needs the ring thermistor; without one it "
    "keeps its previous setting)";
constexpr const char* kMarginDescription = "Regulate target (°C above dew point, 0-10)";

// Sensor ranges are generous bounds so live readings always sit inside [Min, Max] (ConformU checks this).
constexpr std::array<SwitchInfo, kSwitchCount> kSwitches{{
    {"Dew Heater 1 Power", kPowerDescription, 0, 100, 1, true, false},
    {"Dew Heater 1 Aggression", kAggressionDescription, 0, 10, 1, true, false},
    {"Dew Heater 1 Mode", "Dew heater 1 mode: 1 auto, 0 manual or shorted (read-only)", 0, 1, 1, false, false},
    {"Dew Heater 1 Output", kOutputDescription, 0, 120, 0.01, false, false},
    {"Dew Heater 1 Ring Temperature", "Dew heater 1 thermistor (degC, read-only); an error when none is attached", -127,
     150, 0.001, false, true},
    {"Dew Heater 2 Power", kPowerDescription, 0, 100, 1, true, false},
    {"Dew Heater 2 Aggression", kAggressionDescription, 0, 10, 1, true, false},
    {"Dew Heater 2 Mode", "Dew heater 2 mode: 1 auto, 0 manual or shorted (read-only)", 0, 1, 1, false, false},
    {"Dew Heater 2 Output", kOutputDescription, 0, 120, 0.01, false, false},
    {"Dew Heater 2 Ring Temperature", "Dew heater 2 thermistor (degC, read-only); an error when none is attached", -127,
     150, 0.001, false, true},
    {"12V Output", "12 V output on/off", 0, 1, 1, true, false},
    {"Ambient Temperature", "Ambient temperature (degC, read-only)", -127, 150, 0.001, false, true},
    {"Humidity", "Relative humidity (%, read-only)", 0, 100, 1, false, false},
    {"Dew Point", "Dew point (degC, read-only)", -127, 150, 0.001, false, true},
    {"Input Voltage", "Input voltage (V, read-only)", 0, 20, 0.001, false, false},
    {"Input Current", "Input current (A, read-only)", 0, 10, 0.001, false, false},
    {"Dew Heater 1 Regulate", kRegulateDescription, 0, 1, 1, true, false},
    {"Dew Heater 1 Dew Margin", kMarginDescription, 0, 10, 0.5, true, false},
    {"Dew Heater 2 Regulate", kRegulateDescription, 0, 1, 1, true, false},
    {"Dew Heater 2 Dew Margin", kMarginDescription, 0, 10, 0.5, true, false},
}};

const SwitchInfo& info(int id) { return kSwitches[static_cast<std::size_t>(id)]; }

// Every decoded reading lands inside its switch's [Min, Max]: a temperature out of range or not finite reads as
// "no sensor", anything else is clamped (the wandererastro NaN lesson).
double sanitize(int id, double value) {
    const auto& s = info(id);
    if (s.temperature) return std::isfinite(value) && value >= s.min && value <= s.max ? value : kNoTemperature;
    if (!std::isfinite(value)) return s.min;
    return std::clamp(value, s.min, s.max);
}

bool is_auto_port(const std::string& path) { return path.empty() || path == "auto"; }

}  // namespace

namespace detail {

// The shared CGX transport names itself in its errors ("Celestron CGX USB: ..."); an operator of this controller
// must not be sent looking at a mount. Same code, the transport's prefix replaced by this driver's.
std::string dew_heater_message(const std::string& message) {
    for (const char* prefix : {"Celestron CGX USB: ", "Celestron CGX TCP: "}) {
        const std::string p(prefix);
        if (message.rfind(p, 0) == 0) return std::string(kTag) + ": " + message.substr(p.size());
    }
    std::string text = message;
    for (const std::string from : {"Celestron CGX USB", "Celestron CGX TCP", "Celestron CGX"}) {
        for (auto at = text.find(from); at != std::string::npos; at = text.find(from, at)) {
            text.replace(at, from.size(), kTag);
            at += std::string(kTag).size();
        }
    }
    return text;
}

}  // namespace detail

namespace {

using detail::dew_heater_message;

[[noreturn]] void rethrow_as_dew_heater(const AlpacaException& e) {
    throw AlpacaException(dew_heater_message(e.what()), e.error_code());
}

}  // namespace

class CelestronDewHeaterSwitchDriver final : public SwitchDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    // `manual`: the configuration names the port (Connection is Manual), so an empty path refuses the connect
    // instead of auto-detecting.
    CelestronDewHeaterSwitchDriver(int device_number, std::string port_path,
                                   util::TaskClock& clock = util::default_task_clock(), bool manual = false,
                                   std::function<void()> before_write_publish = {})
        : AsyncConnectable(kTag),
          clock_(clock),
          device_number_(device_number),
          port_path_(std::move(port_path)),
          manual_(manual),
          before_write_publish_(std::move(before_write_publish)),
          state_(
              clock_, state_poll_generation_, poll_config(), [this] { return probe(); },
              [this] { release_lost_link(); }) {
        for (std::size_t id = 0; id < kSwitches.size(); ++id) switch_names_[id] = kSwitches[id].name;
    }

    ~CelestronDewHeaterSwitchDriver() override {
        // Blocks new connection tasks, then joins the in-flight one; MUST be
        // first, before members the task touches are destroyed (base contract).
        shutdown_connection();
        state_.stop_and_join();
        if (connected_.load()) {
            try {
                // Qualified: virtual dispatch is gone in a destructor anyway.
                CelestronDewHeaterSwitchDriver::set_connected(false);
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN(kTag, "Error during dew heater destruction: " + std::string(e.what()));
            }
        }
    }

    int get_device_number() const override { return device_number_; }
    std::string get_name() const override { return kProduct; }
    DeviceType get_device_type() const override { return DeviceType::Switch; }
    std::string fallback_unique_id() const override { return "CELESTRON_DEWHEATER_" + std::to_string(device_number_); }
    std::string get_description() const override { return "Celestron Smart DewHeater Controller 2x (USB)"; }
    std::string get_driver_info() const override { return "AlpacaCore Celestron Smart DewHeater Controller Driver"; }
    std::string get_driver_version() const override { return alpacacore::kVersion; }
    int get_interface_version() const override { return 3; }

    // Controller firmware captured at connect; web UI only, never DriverInfo.
    std::optional<std::string> get_device_firmware() const override {
        std::lock_guard<std::mutex> lock(firmware_mutex_);
        if (firmware_.empty()) return std::nullopt;
        return firmware_;
    }

    // Lock-free. A poll unanswered for util::kLinkStalenessBound latches the loss in state_, and a pulled cable
    // latches it in the wrapper at once (decision 0009); Connected reads false without a reconnect.
    bool get_connected() const override { return connected_.load() && !link_lost(); }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    void set_connected(bool connected) override {
        // One transition at a time (open-astro#333); getters never take this.
        std::lock_guard<std::mutex> transition(transition_mutex_);
        // A lost link counts as disconnected for a connect; the disconnect gate takes the raw connected_, so
        // Connected=false still tears down a lost link (decision 0009).
        const bool live = connected_.load() && !link_lost();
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
                // Stale connection over a lost link: start from a clean driver.
                teardown_locked();
            }
            (void)link_lost_at_.consume();  // the relink consumes the loss stamp (decision 0009 rule 3)
            // Auto-detect resolves here, at connect, never in the factory; a configured port is used as given. A
            // Manual entry with no port (empty or "auto") refuses without scanning or opening anything, as the
            // Gemini PDH switch does.
            if (manual_ && is_auto_port(port_path_)) {
                throw AlpacaException(
                    "Connection is Manual but no serial port path is set; set portPath or choose Auto-detect",
                    AlpacaError::NotConnected);
            }
            active_port_ = is_auto_port(port_path_) ? resolve_auto_port() : port_path_;
            try {
                protocol_.connect_serial(active_port_, AuxLinkSpeed::Baud115200);
            } catch (const AlpacaException& e) {
                rethrow_as_dew_heater(e);
            }
            try {
                check_identity();
                check_port_layout();
                // First frame before Connected reads true, so a getter has an answer the moment Connect returns.
                // A lost first reply gets one retry; a connect whose retry also publishes nothing fails.
                state_.reset();
                for (auto& shorted : shorted_) shorted.store(false);
                reset_regulation();
                if (!state_.start()) {
                    state_.stop_and_join();
                    state_.reset();
                    if (!protocol_.link_alive()) {
                        throw AlpacaException(protocol_.link_fault(), AlpacaError::NotConnected);
                    }
                    throw AlpacaException("Celestron dew heater did not answer the first state poll",
                                          AlpacaError::DriverException);
                }
            } catch (...) {
                {
                    std::lock_guard<std::mutex> lock(firmware_mutex_);
                    firmware_.clear();
                }
                protocol_.disconnect();
                throw;
            }
            connected_.store(true);
            ALPACA_LOG_INFO(kTag, "Dew heater connected on " + active_port_ + " (firmware " +
                                      get_device_firmware().value_or("unknown") + ")");
        } else {
            fall_back_on_disconnect();
            teardown_locked();
            ALPACA_LOG_INFO(kTag, "Dew heater disconnected");
        }
    }

    // Auto-detect: the first controller the scan finds. A port a connected dew heater holds is listed by the scan
    // but passed over while another is free; if it is the only one, its link claim refuses the connect and names
    // the holder. Caller holds transition_mutex_.
    static std::string resolve_auto_port() {
        const auto ports = scan_celestron_dew_heater_ports();
        if (ports.empty()) {
            throw AlpacaException(util::serial_auto_detect_failed_message(kProduct), AlpacaError::NotConnected);
        }
        for (const auto& port : ports) {
            if (util::serial_candidate_use(port, kTag) != util::SerialCandidateUse::HeldBySibling) {
                return port;
            }
        }
        return ports.front();
    }

    // The disconnect exception: a clean Disconnect (or destruction) sends each regulating heater back to its captured
    // setting before the port closes, never over a lost link. With no heater regulating it sends nothing and, as
    // merged, never waits on command_mutex_ (a write in flight then reports NotConnected): regulation_closed_ refuses
    // a Regulate on from here, so the view read in the same hold is final. Regulate is cleared in the same
    // command_mutex_ hold as the fallback, so a poll that takes command_mutex_ after it (before teardown_locked()
    // joins the poll) sends no regulator level after the fallback. A failed fallback is WARNed and the teardown goes
    // on. Lock order: transition_mutex_ (the caller's), then command_mutex_, then the wrapper's.
    void fall_back_on_disconnect() {
        {
            std::lock_guard<std::mutex> lock(regulation_view_mutex_);
            regulation_closed_ = true;
            if (std::none_of(regulation_view_.begin(), regulation_view_.end(),
                             [](const RegulationView& view) { return view.regulate; })) {
                return;
            }
        }
        std::lock_guard<std::mutex> command(command_mutex_);
        const bool live = connected_.load() && !link_lost() && protocol_.is_connected();
        for (int heater = 0; heater < kHeaterCount; ++heater) {
            auto& regulation = regulation_[static_cast<std::size_t>(heater)];
            if (!regulation.regulate) continue;
            regulation.regulate = false;
            publish_regulation_locked(heater);
            if (!live || !protocol_.link_alive()) continue;
            try {
                fall_back_locked(heater);
            } catch (const std::exception& e) {
                ALPACA_LOG_WARN(kTag, "Dew heater " + std::to_string(heater + 1) +
                                          " fallback on disconnect was not acknowledged; it may still be at its "
                                          "regulated level: " +
                                          dew_heater_message(e.what()));
            }
        }
    }

    // The disconnect body, shared by the explicit disconnect and the stale-link reconnect. Caller holds
    // transition_mutex_. Sends nothing: the controller keeps running its own settings (a regulating heater's
    // fallback is fall_back_on_disconnect(), before this).
    void teardown_locked() {
        // Driver state first, transport close second (driver-lifecycle.instructions.md, issue #387).
        {
            std::lock_guard<std::mutex> lock(firmware_mutex_);
            firmware_.clear();
        }
        connected_.store(false);
        state_.stop_and_join();
        state_.reset();
        protocol_.disconnect();
    }

    // --- Switch interface ---

    int get_max_switch() const override { return kSwitchCount; }

    bool get_can_write(int id) const override {
        validate_id(id);
        return info(id).writable;
    }

    bool get_can_async(int id) const override {
        validate_id(id);
        return false;
    }

    bool get_switch(int id) const override { return get_switch_value(id) > info(id).min; }

    void set_switch(int id, bool state) override {
        validate_id(id);
        set_switch_value(id, state ? info(id).max : info(id).min);
    }

    void set_async(int id, bool /*state*/) override {
        validate_id(id);
        ensure_connected();
        throw AlpacaException("Async switch control not supported", AlpacaError::NotImplemented);
    }

    // Regulate, Dew Margin and the Power a regulating heater returns to come from regulation_view_, never the device.
    double get_switch_value(int id) const override {
        validate_id(id);
        const auto frame = served_frame();
        if (is_regulation(id)) {
            const auto view = regulation_view(regulation_heater(id));
            return is_margin(id) ? view.margin_c : (view.regulate ? 1.0 : 0.0);
        }
        if (id < kHeaterCount * kSwitchesPerHeater && id % kSwitchesPerHeater == kHeaterPower) {
            if (const auto power = regulation_view(id / kSwitchesPerHeater).power_pct) return *power;
        }
        if (!has_reading(id, frame)) {
            throw AlpacaException("The controller reports no " + std::string(info(id).name) + " reading",
                                  AlpacaError::DriverException);
        }
        return value_of(id, frame);
    }

    void set_switch_value(int id, double value) override {
        // PowerPortSwitchDriver order: id, finite, range, connection, link fault, writability.
        validate_id(id);
        const auto& s = info(id);
        if (!std::isfinite(value)) {
            throw AlpacaException("Switch value must be a finite number", AlpacaError::InvalidValue);
        }
        if (value < s.min || value > s.max) {
            throw AlpacaException(
                std::string(s.name) + " must be between " + format_number(s.min) + " and " + format_number(s.max),
                AlpacaError::InvalidValue);
        }
        (void)served_frame();  // NotConnected, or DriverException while the link fault is latched
        if (!s.writable) {
            throw AlpacaException("Switch " + std::to_string(id) + " is read-only", AlpacaError::NotImplemented);
        }
        // Quantise before commanding and recording, so the reported value is what went on the wire; clamp after,
        // as step accumulation has its own FP error (wandererastro_box_switch_driver.cpp).
        const double quantised = std::clamp(s.min + std::round((value - s.min) / s.step) * s.step, s.min, s.max);
        if (is_margin(id)) {
            set_margin(regulation_heater(id), quantised);
            return;
        }
        write(id, static_cast<int>(std::lround(quantised)));
    }

    void set_async_value(int id, double /*value*/) override {
        validate_id(id);
        ensure_connected();
        throw AlpacaException("Async switch control not supported", AlpacaError::NotImplemented);
    }

    bool get_state_change_complete(int id) const override {
        validate_id(id);
        ensure_connected();
        return true;
    }

    std::string get_switch_name(int id) const override {
        validate_id(id);
        std::lock_guard<std::mutex> lock(names_mutex_);
        return switch_names_[static_cast<std::size_t>(id)];
    }

    void set_switch_name(int id, const std::string& name) override {
        validate_id(id);
        std::lock_guard<std::mutex> lock(names_mutex_);
        switch_names_[static_cast<std::size_t>(id)] = name;
    }

    std::string get_switch_description(int id) const override {
        validate_id(id);
        return info(id).description;
    }

    double get_min_switch_value(int id) const override {
        validate_id(id);
        return info(id).min;
    }

    double get_max_switch_value(int id) const override {
        validate_id(id);
        return info(id).max;
    }

    double get_switch_step(int id) const override {
        validate_id(id);
        return info(id).step;
    }

private:
    struct HeaterFrame {
        int power = 0;  // percent of level 255
        int aggression = 0;
        bool automatic = false;  // false while manual or shorted
        double watts = 0.0;
        double ring_c = kNoTemperature;
    };

    struct StateFrame {
        std::array<HeaterFrame, kHeaterCount> heaters{};
        bool output_12v = false;
        double ambient_c = kNoTemperature;
        double humidity = 0.0;
        double dew_point_c = kNoTemperature;
        double input_volts = 0.0;
        double input_amps = 0.0;
    };

    static util::PolledState<StateFrame>::Config poll_config() {
        return {kStatePollPeriod, kFaultThreshold, kStateMaxAge, kTag};
    }

    static std::string format_number(double value) {
        char text[32];
        std::snprintf(text, sizeof(text), "%g", value);
        return text;
    }

    static double value_of(int id, const StateFrame& frame) {
        double value = 0.0;
        if (id < kHeaterCount * kSwitchesPerHeater) {
            const auto& heater = frame.heaters[static_cast<std::size_t>(id / kSwitchesPerHeater)];
            switch (id % kSwitchesPerHeater) {
                case kHeaterPower:
                    value = heater.power;
                    break;
                case kHeaterAggression:
                    value = heater.aggression;
                    break;
                case kHeaterMode:
                    value = heater.automatic ? 1.0 : 0.0;
                    break;
                case kHeaterOutput:
                    value = heater.watts;
                    break;
                default:
                    value = heater.ring_c;
                    break;
            }
        } else {
            switch (id) {
                case k12VOutput:
                    value = frame.output_12v ? 1.0 : 0.0;
                    break;
                case kAmbient:
                    value = frame.ambient_c;
                    break;
                case kHumidity:
                    value = frame.humidity;
                    break;
                case kDewPoint:
                    value = frame.dew_point_c;
                    break;
                case kInputVoltage:
                    value = frame.input_volts;
                    break;
                default:
                    value = frame.input_amps;
                    break;
            }
        }
        return sanitize(id, value);
    }

    // No ambient sensor: the controller then reports exactly -50 degC and 0 %. Either value alone is a reading.
    static bool ambient_absent(const StateFrame& frame) { return frame.ambient_c == -50.0 && frame.humidity == 0.0; }

    // False when the sensor behind @p id is not there or its temperature is out of range.
    static bool has_reading(int id, const StateFrame& frame) {
        if ((id == kAmbient || id == kHumidity || id == kDewPoint) && ambient_absent(frame)) return false;
        return !info(id).temperature || value_of(id, frame) != kNoTemperature;
    }

    // The heater setting Regulate returns to: Auto at an aggression, or Manual at a power.
    struct RestoreState {
        bool automatic;
        int aggression;
        int power_pct;
    };

    // Per heater, under command_mutex_; reset at every connect. Getters read regulation_view_ instead.
    struct HeaterRegulation {
        bool regulate = false;
        double margin_c = kDefaultMarginC;
        std::optional<RestoreState> restore;
        std::optional<int> last_level_sent;
        bool inputs_valid = true;
        bool fallback_pending = false;  // invalid inputs and the fallback not yet on the wire
        double integral_pct = 0.0;      // the regulator's integral term
        bool write_failing = false;     // the last regulator write went unacknowledged (WARNed once)
    };

    // What the getters serve of HeaterRegulation: Regulate, Dew Margin and, while regulating towards a Manual
    // setting, the Power that Regulate off returns to.
    struct RegulationView {
        bool regulate = false;
        double margin_c = kDefaultMarginC;
        std::optional<int> power_pct;
    };

    // One write on the wire, then the commanded values (and the mode the write selects) published at once. Regulate
    // sends only when it turns off; Power while regulating sends only while the regulation is paused; Aggression also
    // turns Regulate off.
    void write(int id, int value) {
        std::lock_guard<std::mutex> command(command_mutex_);
        if (is_regulation(id)) {
            set_regulate_locked(regulation_heater(id), value != 0);
            return;
        }
        auto session = protocol_.session_generation();
        const int heater = id / kSwitchesPerHeater;
        const bool regulating = id != k12VOutput && regulation_[static_cast<std::size_t>(heater)].regulate;
        if (regulating && id % kSwitchesPerHeater == kHeaterPower) {
            set_restore_power_locked(heater, value, session);
            return;
        }
        // Aggression while regulating: the client takes the heater back, with no fallback. Regulate turns off only
        // once the write is on the wire; a failed write leaves it on, so the heater is never left uncontrolled.
        try {
            send_locked(id, value, session);
        } catch (const AlpacaException& e) {
            rethrow_as_dew_heater(e);
        }
        if (regulating) regulation_[static_cast<std::size_t>(heater)].regulate = false;
        publish_then_view(id, value, session, regulating ? heater : -1);
    }

    // Power while regulating sets the restore to Manual at `value`. While the regulator runs nothing is sent (its own
    // level is on the heater); while it is paused the restore is what the heater should be at, so the new one is sent
    // and published as the Power write it is, its error reaching the client. A send that fails puts the old restore
    // back, as any failed write leaves the value it did not change, and leaves the fallback pending: unknown whether
    // the new level landed, the next paused poll sends the old restore again, so the heater ends at what Power reads.
    // Caller holds command_mutex_.
    void set_restore_power_locked(int heater, int value, std::uint64_t session) {
        auto& regulation = regulation_[static_cast<std::size_t>(heater)];
        const auto previous = regulation.restore;
        const int aggression = previous ? previous->aggression : 0;
        regulation.restore = RestoreState{.automatic = false, .aggression = aggression, .power_pct = value};
        if (regulation.inputs_valid) {
            publish_regulation_locked(heater);
            return;
        }
        const int id = heater * kSwitchesPerHeater + kHeaterPower;
        try {
            send_locked(id, value, session);
        } catch (const AlpacaException& e) {
            regulation.restore = previous;
            regulation.fallback_pending = true;
            rethrow_as_dew_heater(e);
        }
        regulation.fallback_pending = false;
        regulation.last_level_sent.reset();
        publish_then_view(id, value, session, heater);
    }

    // publish_write(), then the regulation view of `heater` (none at -1) whether or not the publish throws, so a
    // getter never sees Regulate off before the heater's new values. Caller holds command_mutex_.
    void publish_then_view(int id, int value, std::uint64_t session, int heater) {
        try {
            publish_write(id, value, session);
        } catch (...) {
            if (heater >= 0) publish_regulation_locked(heater);
            throw;
        }
        if (heater >= 0) publish_regulation_locked(heater);
    }

    // Off to on captures the served setting and sends nothing; on to off sends it back (fall_back_locked) and
    // publishes it as the Power or Aggression write it is. Either way, a Regulate already in that state is a no-op.
    // A fallback that fails leaves Regulate on, its restore kept: the client gets the error and the heater stays
    // under control. Caller holds command_mutex_.
    void set_regulate_locked(int heater, bool on) {
        auto& regulation = regulation_[static_cast<std::size_t>(heater)];
        if (regulation.regulate == on) return;
        if (on) {
            const auto served = served_frame().heaters[static_cast<std::size_t>(heater)];
            // Turned on and published in one regulation_view_mutex_ hold, refused once a Disconnect has begun: a
            // Disconnect that read no heater regulating never has one turn on behind it (fall_back_on_disconnect()).
            std::lock_guard<std::mutex> lock(regulation_view_mutex_);
            if (regulation_closed_) throw AlpacaException("Dew heater not connected", AlpacaError::NotConnected);
            regulation.restore =
                RestoreState{.automatic = served.automatic, .aggression = served.aggression, .power_pct = served.power};
            regulation.last_level_sent.reset();
            regulation.inputs_valid = true;
            regulation.fallback_pending = false;
            regulation.integral_pct = 0.0;
            regulation.write_failing = false;
            regulation.regulate = true;
            regulation_view_[static_cast<std::size_t>(heater)] = view_of(regulation);
            return;
        }
        // Regulate on always has a restore: turning on sets it, and only a connect (reset_regulation) clears both.
        // One line, so the guard no state reaches leaves no uncovered line.
        const auto restored = restore_write(heater);
        if (!restored) throw AlpacaException("Dew heater " + std::to_string(heater + 1) + " has no setting to restore");
        auto session = protocol_.session_generation();
        try {
            fall_back_locked(heater, session);
        } catch (const AlpacaException& e) {
            rethrow_as_dew_heater(e);
        }
        regulation.regulate = false;
        publish_then_view(restored->first, restored->second, session, heater);
    }

    // Dew Margin is the regulator's target alone: stored, nothing sent.
    void set_margin(int heater, double margin_c) {
        std::lock_guard<std::mutex> command(command_mutex_);
        regulation_[static_cast<std::size_t>(heater)].margin_c = margin_c;
        publish_regulation_locked(heater);
    }

    // The user write that puts the heater back to its restore: Aggression (Auto, off at 0) or Power (Manual). None
    // without a captured restore. Caller holds command_mutex_.
    std::optional<std::pair<int, int>> restore_write(int heater) const {
        const auto& restore = regulation_[static_cast<std::size_t>(heater)].restore;
        if (!restore) return std::nullopt;
        const int base = heater * kSwitchesPerHeater;
        if (restore->automatic) return std::pair{base + kHeaterAggression, restore->aggression};
        return std::pair{base + kHeaterPower, restore->power_pct};
    }

    // Fall back: send the heater's restore (Auto: 0x16 [idx, aggression], with the manual-0 follow-up at aggression
    // 0; Manual: 0x17 [idx, level]); nothing without one. Exchanges only, nothing published. Caller holds
    // command_mutex_; an exchange failure propagates unrewritten.
    void fall_back_locked(int heater) {
        auto session = protocol_.session_generation();
        fall_back_locked(heater, session);
    }

    void fall_back_locked(int heater, std::uint64_t& session) {
        if (const auto restored = restore_write(heater)) send_locked(restored->first, restored->second, session);
    }

    // The exchanges of a Power, Aggression or 12 V write. Caller holds command_mutex_.
    void send_locked(int id, int value, std::uint64_t& session) {
        if (id == k12VOutput) {
            command_exchange(dew::Cmd::SetPortEnabled, {kPowerPortIndex, static_cast<std::uint8_t>(value)});
            return;
        }
        const auto index = static_cast<std::uint8_t>(id / kSwitchesPerHeater);
        if (id % kSwitchesPerHeater == kHeaterPower) {
            command_exchange(dew::Cmd::DhEnableManual,
                             {index, static_cast<std::uint8_t>(dew::level_from_percent(value))});
        } else {
            command_exchange(dew::Cmd::DhEnableAuto, {index, static_cast<std::uint8_t>(value)});
            if (value == 0) turn_off_after_auto_zero(index, session);
        }
    }

    // Publishes the values a sent write commanded, unless the session it went out on has ended.
    void publish_write(int id, int value, std::uint64_t session) {
        if (before_write_publish_) before_write_publish_();
        // A disconnect and reconnect in between reset the state for its own session.
        if (protocol_.session_generation() != session) {
            throw AlpacaException("Dew heater not connected", AlpacaError::NotConnected);
        }
        state_.write([id, value](StateFrame& frame) {
            if (id == k12VOutput) {
                frame.output_12v = value != 0;
                return;
            }
            auto& heater = frame.heaters[static_cast<std::size_t>(id / kSwitchesPerHeater)];
            if (id % kSwitchesPerHeater == kHeaterPower) {
                heater.power = value;
                heater.automatic = false;
            } else {
                heater.aggression = value;
                heater.automatic = value > 0;
                if (value == 0) heater.power = 0;
            }
        });
    }

    // Copies a heater's regulation_ into the view the getters read. Caller holds command_mutex_.
    void publish_regulation_locked(int heater) {
        const auto view = view_of(regulation_[static_cast<std::size_t>(heater)]);
        std::lock_guard<std::mutex> lock(regulation_view_mutex_);
        regulation_view_[static_cast<std::size_t>(heater)] = view;
    }

    static RegulationView view_of(const HeaterRegulation& regulation) {
        RegulationView view{.regulate = regulation.regulate, .margin_c = regulation.margin_c, .power_pct = {}};
        if (regulation.regulate && regulation.restore && !regulation.restore->automatic) {
            view.power_pct = regulation.restore->power_pct;
        }
        return view;
    }

    RegulationView regulation_view(int heater) const {
        std::lock_guard<std::mutex> lock(regulation_view_mutex_);
        return regulation_view_[static_cast<std::size_t>(heater)];
    }

    // Connect: Regulate off, the default Dew Margin, nothing captured. No I/O. Caller holds transition_mutex_.
    void reset_regulation() {
        std::lock_guard<std::mutex> command(command_mutex_);
        regulation_ = {};
        for (int heater = 0; heater < kHeaterCount; ++heater) publish_regulation_locked(heater);
        std::lock_guard<std::mutex> lock(regulation_view_mutex_);
        regulation_closed_ = false;
    }

    // One write exchange. Caller holds command_mutex_. A lost poll reply must not fail this write; the resync only
    // flushes, so a timed-out write is never resent by it.
    void command_exchange(dew::Cmd command, std::vector<std::uint8_t> payload) {
        resync_if_needed();
        (void)exchange(command, std::move(payload));
    }

    // Auto at aggression 0 keeps heating; manual level 0 turns the heater off. That follow-up is idempotent, so a
    // lost reply gets one retry: giving up would leave the heater in auto 0, still heating, after the client asked
    // for off. Caller holds command_mutex_. A failed exchange bumps the wrapper's session generation once, so the
    // retry runs only on a port still open and when nothing else moved it (no disconnect or reconnect since);
    // `session` then takes that one bump alone, so the write's own session check still catches any other.
    void turn_off_after_auto_zero(std::uint8_t index, std::uint64_t& session) {
        const auto warn_still_heating = [index] {
            ALPACA_LOG_WARN(kTag, "Dew heater " + std::to_string(index + 1) +
                                      " may still be heating in auto with aggression 0: the manual level 0 that "
                                      "turns it off was not acknowledged");
        };
        try {
            command_exchange(dew::Cmd::DhEnableManual, {index, 0});
            return;
        } catch (const AlpacaException&) {
            // The port gone or closed, or another session since: nothing to retry on.
            if (!protocol_.link_alive() || !protocol_.is_connected() || protocol_.session_generation() != session + 1) {
                warn_still_heating();
                throw;
            }
            ++session;  // the one bump the failed exchange made
        }
        try {
            command_exchange(dew::Cmd::DhEnableManual, {index, 0});
        } catch (const AlpacaException&) {
            warn_still_heating();
            throw;
        }
    }

    std::vector<std::uint8_t> exchange(std::uint8_t destination, std::uint8_t command,
                                       std::vector<std::uint8_t> payload = {}) {
        return protocol_
            .exchange(AuxFrame{.source = dew::kSource,
                               .destination = destination,
                               .command = command,
                               .payload = std::move(payload)},
                      kExchangeTimeout)
            .payload;
    }

    std::vector<std::uint8_t> exchange(dew::Cmd command, std::vector<std::uint8_t> payload = {}) {
        return exchange(dew::kPorts, static_cast<std::uint8_t>(command), std::move(payload));
    }

    // A timed-out exchange leaves the AUX stream desynchronized; resync() flushes stale input on the port already
    // held and never reopens one, so a write racing a disconnect cannot leave the port open behind it.
    void resync_if_needed() {
        if (!protocol_.is_healthy()) {
            protocol_.resync();
        }
    }

    // Connect: GET_VERSION then GET_MODEL at 0xBB; model 1 is the 2x. A silent port is not this controller.
    void check_identity() {
        std::vector<std::uint8_t> version;
        std::vector<std::uint8_t> model;
        try {
            version = exchange(dew::kIdentity, static_cast<std::uint8_t>(dew::Cmd::GetVersion));
            model = exchange(dew::kIdentity, static_cast<std::uint8_t>(dew::Cmd::GetModel));
        } catch (const AlpacaException& e) {
            if (!protocol_.link_alive()) throw AlpacaException(protocol_.link_fault(), AlpacaError::NotConnected);
            if (e.error_code() != AlpacaError::DriverException) rethrow_as_dew_heater(e);
            throw AlpacaException("No Celestron Smart DewHeater Controller answered on " + active_port_ +
                                      "; check portPath or use auto-detect",
                                  AlpacaError::NotConnected);
        }
        if (model.empty() || model[0] != 1) {
            const std::string reported = model.empty() ? std::string("none") : std::to_string(model[0]);
            throw AlpacaException("The device on " + active_port_ +
                                      " is not a Celestron Smart DewHeater Controller 2x (model " + reported +
                                      "); check portPath",
                                  AlpacaError::NotConnected);
        }
        std::string text;
        try {
            text = dew::decode_version(version);
        } catch (const std::invalid_argument&) {
            ALPACA_LOG_WARN(kTag, "Dew heater version reply is too short; firmware unknown");
        }
        std::lock_guard<std::mutex> lock(firmware_mutex_);
        firmware_ = text;
    }

    // Connect: three ports, heater 1, heater 2 and the 12 V port, in that order.
    void check_port_layout() {
        std::string seen;
        bool matches = false;
        try {
            const auto count = exchange(dew::Cmd::GetNumberOfPorts);
            seen = count.empty() ? std::string("no port count") : std::to_string(count[0]) + " ports";
            if (!count.empty() && count[0] == kPortLayout.size()) {
                matches = true;
                for (std::size_t i = 0; i < kPortLayout.size(); ++i) {
                    const auto port = exchange(dew::Cmd::GetPortInfo, {static_cast<std::uint8_t>(i)});
                    char id[8];
                    std::snprintf(id, sizeof(id), " %02x", port.empty() ? 0 : port[0]);
                    seen += id;
                    if (port.empty() || port[0] != kPortLayout[i]) matches = false;
                }
            }
        } catch (const AlpacaException& e) {
            if (!protocol_.link_alive()) throw AlpacaException(protocol_.link_fault(), AlpacaError::NotConnected);
            if (e.error_code() != AlpacaError::DriverException) rethrow_as_dew_heater(e);
            seen += " (no answer)";
            matches = false;
        }
        if (!matches) {
            throw AlpacaException("The device on " + active_port_ +
                                      " does not report the Celestron Smart DewHeater Controller 2x port layout (" +
                                      seen + "); check portPath",
                                  AlpacaError::NotConnected);
        }
    }

public:
    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return link_lost_at_.consume();
    }

private:
    // The poll's on_lost(), once per loss: the stamp (decision 0009 rule 3, the task clock) and the transport release.
    void release_lost_link() {
        link_lost_at_.note(clock_.now());
        protocol_.disconnect();
    }

    // The single fault text (decision 0009, point 5): the wrapper's loss reason for a pulled cable, else the
    // latched poll fault, kept after the link is lost so the management listing says why.
    std::string get_link_fault() const override {
        if (connected_.load() && !protocol_.link_alive()) {
            if (auto lost = protocol_.link_fault(); !lost.empty()) return lost;
        }
        auto fault = state_.fault();
        if (!fault.empty()) return fault;
        return state_.link_lost() ? "no answer to the state poll" : std::string();
    }

    // The TimeStamp of DeviceState is when the frame was measured (decision 0010).
    std::optional<std::chrono::nanoseconds> device_state_age() const override { return state_.age(); }

    // The frame the getters serve (decisions 0009 and 0010): stale is served, a faulted link throws
    // DriverException, a lost one NotConnected. Getters never touch the device (decisions 0010 and 0016).
    StateFrame served_frame() const {
        ensure_connected();
        return state_.served().value;
    }

    // The poll's exchanges, on the poll thread with no driver lock held. A pulled cable ends the poll in this tick
    // (decision 0009 rule 2a).
    StateFrame probe() {
        try {
            return sample_frame();
        } catch (const std::invalid_argument& e) {
            throw AlpacaException(std::string("short reply: ") + e.what(), AlpacaError::DriverException);
        } catch (const AlpacaException& e) {
            if (!protocol_.link_alive()) state_.lose_link();
            rethrow_as_dew_heater(e);
        } catch (...) {
            if (!protocol_.link_alive()) state_.lose_link();
            throw;
        }
    }

    // Under command_mutex_, so a poll exchange never lands between a write's exchanges (or between its resync and
    // its first exchange). Lock order: command_mutex_, then the wrapper's. The poll runs on the PolledState slot (or
    // inline in start() at connect), never on a getter's thread, so no getter waits on this.
    // Regulation runs at its end, in the same hold: its writes are plain exchanges, never state_.write(), whose
    // publish guard would drop this poll's frame (decision 0010) and, regulating every poll, lose the link.
    StateFrame sample_frame() {
        std::lock_guard<std::mutex> command(command_mutex_);
        StateFrame frame;
        try {
            read_frame_locked(frame);
        } catch (...) {
            pause_regulation_locked("the state poll failed");
            throw;
        }
        regulate_locked(frame);
        return frame;
    }

    // The poll's reads. Caller holds command_mutex_.
    void read_frame_locked(StateFrame& frame) {
        resync_if_needed();
        for (int i = 0; i < kHeaterCount; ++i) {
            const auto reply = exchange(dew::Cmd::GetDhPortInfo, {static_cast<std::uint8_t>(i)});
            const auto status = dew::decode_heater_status(reply);
            auto& heater = frame.heaters[static_cast<std::size_t>(i)];
            heater.power = dew::percent_from_level(status.level_raw);
            heater.aggression = status.aggression;
            heater.automatic = status.is_auto && !status.shorted;
            heater.watts = status.watts;
            heater.ring_c = status.ring_c.value_or(kNoTemperature);
            note_shorted(i, status.shorted);
        }
        const auto power_port = dew::decode_power_port(exchange(dew::Cmd::GetPortInfo, {kPowerPortIndex}));
        frame.output_12v = power_port.enabled;
        note_shorted(kPowerPortIndex, power_port.shorted);
        const auto environment = dew::decode_environment(exchange(dew::Cmd::GetEnvironment));
        frame.ambient_c = environment.ambient_c;
        frame.humidity = environment.humidity_pct;
        frame.dew_point_c = environment.dew_point_c;
        const auto input = dew::decode_input_power(exchange(dew::Cmd::GetInputPower));
        frame.input_volts = input.volts;
        frame.input_amps = input.amps;
    }

    // The level (Manual percent, 0-100) that moves `ring_c` towards `target_c`; see kRegulatorKp. Pure apart from
    // `state`: its integral, and its last_level_sent for the deadband hold.
    static int regulated_level(double ring_c, double target_c, HeaterRegulation& state) {
        const double error = target_c - ring_c;
        if (ring_c >= target_c + kRegulatorOffAboveC) {
            state.integral_pct = 0.0;
            return 0;
        }
        if (state.last_level_sent && std::abs(error) <= kRegulatorDeadbandC) {
            state.integral_pct = std::clamp(*state.last_level_sent - kRegulatorKp * error, 0.0, 100.0);
            return *state.last_level_sent;
        }
        const double proportional = kRegulatorKp * error;
        const double integral = state.integral_pct + kRegulatorKp * error * kRegulatorDtS / kRegulatorTiS;
        const double raw = proportional + integral;
        const bool saturated = (raw > 100.0 && error > 0) || (raw < 0.0 && error < 0);
        if (!saturated) state.integral_pct = std::clamp(integral, 0.0, 100.0);
        return static_cast<int>(std::lround(std::clamp(proportional + state.integral_pct, 0.0, 100.0)));
    }

    // Why a regulating heater cannot be regulated from `frame`, or nullopt when it can.
    std::optional<std::string> invalid_inputs(const StateFrame& frame, int heater) const {
        if (!has_reading(heater * kSwitchesPerHeater + kHeaterRing, frame)) {
            return "no ring thermistor reading";
        }
        if (!has_reading(kDewPoint, frame)) {
            return "no ambient sensor";
        }
        // Dew point cannot exceed the air temperature; more than 1 degC above it is a sensor fault, not weather.
        if (frame.dew_point_c > frame.ambient_c + kDewPointAboveAmbientC) return "dew point above ambient";
        if (shorted_[static_cast<std::size_t>(heater)].load()) return "the heater is shorted";
        return std::nullopt;
    }

    // The end of a poll that read `frame`: each regulating heater with valid inputs gets its level, sent only when it
    // changed (at most one write per heater); one without falls back. Caller holds command_mutex_.
    void regulate_locked(const StateFrame& frame) {
        for (int heater = 0; heater < kHeaterCount; ++heater) {
            auto& regulation = regulation_[static_cast<std::size_t>(heater)];
            if (!regulation.regulate) continue;
            if (const auto reason = invalid_inputs(frame, heater)) {
                pause_heater_locked(heater, *reason);
                continue;
            }
            // The integral is kept across a pause: a warm start from the last conditions, bounded to 0-100 %.
            if (!regulation.inputs_valid) {
                regulation.inputs_valid = true;
                regulation.fallback_pending = false;
                ALPACA_LOG_INFO(kTag, "Dew heater " + std::to_string(heater + 1) + " regulation resumed");
            }
            const auto& served = frame.heaters[static_cast<std::size_t>(heater)];
            const int level = regulated_level(served.ring_c, frame.dew_point_c + regulation.margin_c, regulation);
            if (regulation.last_level_sent == level) continue;
            try {
                command_exchange(dew::Cmd::DhEnableManual, {static_cast<std::uint8_t>(heater),
                                                            static_cast<std::uint8_t>(dew::level_from_percent(level))});
                regulation.last_level_sent = level;
                regulation.write_failing = false;
            } catch (const AlpacaException& e) {
                // A pulled cable ends the poll in this tick, as a lost link (decision 0009 rule 2a).
                if (!protocol_.link_alive()) throw;
                // Unknown whether it landed: the next poll sends its level again. WARN once per run of failures.
                regulation.last_level_sent.reset();
                const std::string text = "Dew heater " + std::to_string(heater + 1) + " regulation level " +
                                         std::to_string(level) +
                                         " % was not acknowledged: " + dew_heater_message(e.what());
                if (regulation.write_failing) {
                    ALPACA_LOG_DEBUG(kTag, text);
                } else {
                    ALPACA_LOG_WARN(kTag, text);
                }
                regulation.write_failing = true;
            }
        }
    }

    // A poll that failed: every regulating heater falls back. Caller holds command_mutex_.
    void pause_regulation_locked(const std::string& reason) {
        for (int heater = 0; heater < kHeaterCount; ++heater) {
            if (regulation_[static_cast<std::size_t>(heater)].regulate) pause_heater_locked(heater, reason);
        }
    }

    // Invalid inputs: WARN once per valid-to-invalid transition and fall back to the captured setting, Regulate kept
    // on. A fallback that fails (or a link already gone) is tried again at the next invalid poll, never on a port
    // that is lost; one that fails because the cable was pulled ends the poll as a lost link. Caller holds
    // command_mutex_.
    void pause_heater_locked(int heater, const std::string& reason) {
        auto& regulation = regulation_[static_cast<std::size_t>(heater)];
        if (regulation.inputs_valid) {
            regulation.inputs_valid = false;
            regulation.fallback_pending = true;
            regulation.write_failing = false;
            ALPACA_LOG_WARN(kTag, "Dew heater " + std::to_string(heater + 1) + " regulation paused (" + reason +
                                      "); back to its setting from before Regulate until it can resume");
        }
        if (!regulation.fallback_pending || !protocol_.link_alive() || !protocol_.is_connected()) return;
        try {
            fall_back_locked(heater);
            regulation.fallback_pending = false;
            regulation.last_level_sent.reset();
        } catch (const AlpacaException& e) {
            // Unknown whether it landed: on resume the regulator sends its level again, even an unchanged one.
            regulation.last_level_sent.reset();
            // A pulled cable ends the poll in this tick (decision 0009 rule 2a), as in regulate_locked().
            if (!protocol_.link_alive()) throw;
            ALPACA_LOG_DEBUG(kTag,
                             "Dew heater " + std::to_string(heater + 1) +
                                 " fallback not acknowledged; retried next poll: " + dew_heater_message(e.what()));
        }
    }

    // Per port (heater 1, heater 2, the 12 V port), logged once per transition, not on every poll.
    void note_shorted(int port, bool shorted) {
        if (shorted_[static_cast<std::size_t>(port)].exchange(shorted) == shorted) return;
        const std::string name =
            port == kPowerPortIndex ? std::string("The 12V output") : "Dew heater " + std::to_string(port + 1);
        if (shorted) {
            ALPACA_LOG_WARN(kTag, name + (port == kPowerPortIndex ? " reports a short"
                                                                  : " is shorted; the controller has turned it off"));
        } else {
            ALPACA_LOG_INFO(kTag, name + " is no longer shorted");
        }
    }

    void validate_id(int id) const {
        if (id < 0 || id >= kSwitchCount) {
            throw AlpacaException("Switch ID out of range", AlpacaError::InvalidValue);
        }
    }

    void ensure_connected() const {
        if (!connected_.load()) {
            throw AlpacaException("Dew heater not connected", AlpacaError::NotConnected);
        }
        if (link_lost()) {
            throw AlpacaException("Dew heater link lost; Connect again once the controller is back",
                                  AlpacaError::NotConnected);
        }
    }

    // Lost when the poll latched it or when the wrapper saw the port gone. Lock-free.
    bool link_lost() const { return state_.link_lost() || !protocol_.link_alive(); }

    util::TaskClock& clock_;
    // Decision 0009 rule 3: when the link was lost, on the task clock; consumed by the next Connect.
    util::LinkLostStamp link_lost_at_;
    int device_number_;
    std::string port_path_;
    bool manual_;
    const std::function<void()> before_write_publish_;
    std::string active_port_;  // the configured port, or the one auto-detect found; under transition_mutex_
    std::atomic<bool> connected_{false};
    CelestronCgxProtocol protocol_{kTag};
    // Serializes the writes (aggression 0 is two exchanges) with the state poll's exchanges. Held across an
    // exchange and taken before the protocol's mutex, by the writes and by the poll's sample_frame(); never by a
    // getter, and never with transition_mutex_ taken after it.
    std::mutex command_mutex_;
    // Regulate, Dew Margin and the captured restore of each heater; under command_mutex_.
    std::array<HeaterRegulation, kHeaterCount> regulation_{};
    // The getters' copy of regulation_, taken after command_mutex_ by its writers and alone by the getters, which
    // never take command_mutex_ (it is held across exchanges).
    mutable std::mutex regulation_view_mutex_;
    std::array<RegulationView, kHeaterCount> regulation_view_{};
    // Under regulation_view_mutex_: set when a Disconnect begins, cleared at connect; refuses a Regulate on between.
    bool regulation_closed_ = false;
    // Per port (heaters 1 and 2, then the 12 V port), whether the last poll saw it shorted; the probe's alone.
    std::array<std::atomic<bool>, kPortLayout.size()> shorted_{};
    util::OperationGeneration state_poll_generation_;
    // The readings served to the getters. Declared after clock_, protocol_ and shorted_, which its probe uses: it
    // is destroyed first and joins its poll body while they are alive.
    util::PolledState<StateFrame> state_;
    // Own mutex, not the base's connection mutex (see the Gemini focuser).
    mutable std::mutex firmware_mutex_;
    std::string firmware_;
    mutable std::mutex names_mutex_;
    std::array<std::string, kSwitchCount> switch_names_;
    std::mutex transition_mutex_;
};

std::unique_ptr<SwitchDriver> create_celestron_dew_heater_switch(int device_number, const std::string& port_path) {
    return std::make_unique<CelestronDewHeaterSwitchDriver>(device_number, port_path);
}

std::unique_ptr<SwitchDriver> create_celestron_dew_heater_switch(int device_number, const std::string& port_path,
                                                                 util::TaskClock& clock) {
    return std::make_unique<CelestronDewHeaterSwitchDriver>(device_number, port_path, clock);
}

std::unique_ptr<SwitchDriver> create_celestron_dew_heater_switch(int device_number, const std::string& port_path,
                                                                 util::TaskClock& clock,
                                                                 std::function<void()> before_write_publish) {
    return std::make_unique<CelestronDewHeaterSwitchDriver>(device_number, port_path, clock, false,
                                                            std::move(before_write_publish));
}

std::unique_ptr<SwitchDriver> create_celestron_dew_heater_switch(int device_number, const std::string& port_path,
                                                                 CelestronDewHeaterConnection connection) {
    return std::make_unique<CelestronDewHeaterSwitchDriver>(device_number, port_path, util::default_task_clock(),
                                                            connection == CelestronDewHeaterConnection::Manual);
}

std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(SwitchDriver& driver) {
    return dynamic_cast<CelestronDewHeaterSwitchDriver&>(driver).consume_link_lost_at_for_testing();
}

}  // namespace alpacacore::vendor::celestron
