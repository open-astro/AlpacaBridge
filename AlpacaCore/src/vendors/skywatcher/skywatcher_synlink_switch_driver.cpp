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

// The Sky-Watcher SynLink (RK3566) Switch: two hardware-PWM dew heaters and three read-only sensors, served by
// util::PowerPortSwitchDriver. The heaters are kernel PWM channels written through sysfs (decision 0027, the sysfs
// PWM backend); the sensors are read by a 1 s poll (util::PolledState) so a getter never waits on a file read
// (decision 0016). The pin map and conversions were checked on the unit 2026-12-20
// (hardware/synlink-rk3566/inventory.md in the open-astro/araos-skywatcher-synlink-rk3566 repository, not this one).

#include <alpacacore/util/async_operation.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/polled_state.h>
#include <alpacacore/util/power_port_switch_driver.h>
#include <alpacacore/vendor/skywatcher/skywatcher_synlink_switch_driver.h>
#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

namespace alpacacore::vendor::skywatcher {

namespace {

constexpr const char* kLogCategory = "SKYWATCHER_SYNLINK";
// The stock firmware's heater period (utility.sh PWM_PERIOD_NS): 0.5 Hz.
constexpr std::int64_t kPeriodNs = 2'000'000'000;
constexpr const char* kSaradcName = "fe720000.saradc";
constexpr const char* kSocZoneType = "cpu-thermal";
// The 12 V input divider and the SARADC full scale (10-bit), from the stock utility.sh.
constexpr double kInputDivider = 16.0376;
constexpr double kAdcMax = 1024.0;
// NTC jack: no probe reads a steady 895, a probe at room temperature ~550; a short reads near 0.
constexpr int kNoProbeRaw = 880;
constexpr int kShortedRaw = 30;
// What the counts between those two convert to (-10.7 to 130.7 degC), to the next whole degree. The probe's own
// limits are not known.
constexpr double kProbeMinC = -11.0;
constexpr double kProbeMaxC = 131.0;

constexpr std::size_t kHeaterCount = 2;
constexpr std::size_t kInputVoltage = static_cast<std::size_t>(SynlinkPort::InputVoltage);
constexpr std::size_t kAmbient = static_cast<std::size_t>(SynlinkPort::AmbientTemperature);

class RealSynlinkSysfs final : public SynlinkSysfs {
public:
    std::optional<std::string> read(const std::string& path) override {
        // read(2), as write() below: a path that opens but cannot be read (EISDIR, EIO) is a failure, not "".
        const int fd = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
        if (fd < 0) return std::nullopt;
        std::string s;
        std::array<char, 256> buf{};
        ssize_t n = 0;
        while ((n = ::read(fd, buf.data(), buf.size())) > 0) s.append(buf.data(), static_cast<std::size_t>(n));
        ::close(fd);
        if (n < 0) return std::nullopt;
        while (!s.empty() && (s.back() == '\n' || s.back() == ' ' || s.back() == '\r')) s.pop_back();
        return s;
    }

    bool write(const std::string& path, const std::string& value) override {
        // One write(2), so the kernel sees the whole attribute value and its errno reaches the log.
        const int fd = ::open(path.c_str(), O_WRONLY | O_CLOEXEC);
        if (fd < 0) {
            const int err = errno;
            ALPACA_LOG_ERROR(kLogCategory, "Cannot open " + path + ": " + std::strerror(err));
            return false;
        }
        const ssize_t n = ::write(fd, value.data(), value.size());
        const int err = errno;
        ::close(fd);
        if (n != static_cast<ssize_t>(value.size())) {
            ALPACA_LOG_ERROR(kLogCategory, "Write of '" + value + "' to " + path + " failed: " + std::strerror(err));
            return false;
        }
        return true;
    }
};

std::optional<long long> parse_int(const std::optional<std::string>& text) {
    if (!text || text->empty()) return std::nullopt;
    try {
        std::size_t used = 0;
        const long long v = std::stoll(*text, &used);
        if (used != text->size()) return std::nullopt;
        return v;
    } catch (const std::exception&) {
        return std::nullopt;
    }
}

std::optional<double> parse_double(const std::optional<std::string>& text) {
    if (!text || text->empty()) return std::nullopt;
    try {
        std::size_t used = 0;
        const double v = std::stod(*text, &used);
        if (used != text->size() || !std::isfinite(v)) return std::nullopt;
        return v;
    } catch (const std::exception&) {
        return std::nullopt;
    }
}

struct SensorFrame {
    double input_volts = 0.0;
    std::optional<double> ambient_c;  // nullopt: no probe (or a shorted jack) on port 13
    std::string ambient_fault;
    double soc_c = 0.0;
};

// The port wrapper util::PowerPortSwitchDriver holds: open(), close(), is_open(), port_count(), get_value(),
// set_value(). Locks: io_mutex_ serialises every sysfs call; mutex_ guards the heater duties and is a leaf never
// held across I/O. The poll's own mutexes are leaves (PolledState).
class SynlinkPorts {
public:
    SynlinkPorts(SynlinkSwitchConfig config, SynlinkSysfs& sysfs, util::TaskClock& clock)
        : config_(std::move(config)),
          sysfs_(sysfs),
          clock_(clock),
          state_(
              clock, generation_,
              util::PolledState<SensorFrame>::Config{std::chrono::seconds(1), 3, std::chrono::milliseconds(2500),
                                                     "SynLink sensors"},
              [this]() -> std::optional<SensorFrame> { return probe(); },
              // Once per loss, on the poll thread: the stamp (decision 0009 rule 3). Local sysfs has no transport
              // to release; the shared driver reads the device disconnected until the client's next Connect.
              [this] {
                  link_lost_at_.note(clock_.now());
                  ALPACA_LOG_ERROR(kLogCategory, "SynLink sensor reads stopped answering");
              }) {}

    SynlinkPorts(SynlinkSwitchConfig config, std::unique_ptr<RealSynlinkSysfs> owned, util::TaskClock& clock)
        : SynlinkPorts(std::move(config), *owned, clock) {
        owned_ = std::move(owned);
    }

    ~SynlinkPorts() { state_.stop_and_join(); }

    SynlinkPorts(const SynlinkPorts&) = delete;
    SynlinkPorts& operator=(const SynlinkPorts&) = delete;

    std::size_t port_count() const { return kSynlinkPortCount; }

    bool is_open() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return open_;
    }

    // The sensor poll latched lost (decision 0009 rule 3): util::PowerPortSwitchDriver then reads Disconnected and
    // the next Connect closes and reopens this wrapper. Lock-free.
    bool link_lost() const { return state_.link_lost(); }

    // The single fault text (decision 0009 rule 5): the poll's last fault, kept after a loss until the next Connect.
    std::string link_fault() const {
        auto fault = state_.fault();
        if (!fault.empty()) return fault;
        return state_.link_lost() ? "no answer to the sensor poll" : std::string();
    }

    void open() {
        (void)link_lost_at_.consume();  // a relink consumes the loss stamp (decision 0009 rule 3)
        std::array<int, kHeaterCount> duties{};
        claim_all(duties);
        // The first probe runs inline here and takes io_mutex_ itself, so it is not held across start().
        state_.reset();
        if (!state_.start()) {
            state_.stop_and_join();
            throw AlpacaException("SynLink sensors did not answer: " + state_.fault(), AlpacaError::NotConnected);
        }
        std::lock_guard<std::mutex> lock(mutex_);
        duties_ = duties;
        open_ = true;
    }

private:
    // Checks the board and takes both heaters over, under io_mutex_.
    void claim_all(std::array<int, kHeaterCount>& duties) {
        std::lock_guard<std::mutex> io(io_mutex_);
        const auto name = sysfs_.read(config_.saradc + "/name");
        if (!name || *name != kSaradcName) {
            throw AlpacaException("SynLink SARADC not found at " + config_.saradc + " (name '" + name.value_or("") +
                                      "', expected '" + kSaradcName + "')",
                                  AlpacaError::NotConnected);
        }
        const auto zone = sysfs_.read(config_.thermal_zone + "/type");
        if (!zone || *zone != kSocZoneType) {
            throw AlpacaException("SynLink SoC thermal zone not found at " + config_.thermal_zone,
                                  AlpacaError::NotConnected);
        }
        for (std::size_t i = 0; i < kHeaterCount; ++i) {
            duties[i] = claim_heater(i);
        }
    }

public:
    // Stops the sensor poll. The heaters keep their duty: hardware PWM runs on with nothing to settle, and a
    // disconnect never power-cycles a port (ascom-contract, GPIO power switches).
    void close() {
        state_.stop_and_join();
        state_.reset();
        std::lock_guard<std::mutex> lock(mutex_);
        open_ = false;
    }

    double get_value(std::size_t index) const {
        if (index < kHeaterCount) {
            std::lock_guard<std::mutex> lock(mutex_);
            return duties_[index];
        }
        const SensorFrame frame = state_.served().value;
        switch (static_cast<SynlinkPort>(index)) {
            case SynlinkPort::InputVoltage:
                return frame.input_volts;
            case SynlinkPort::AmbientTemperature:
                if (!frame.ambient_c) throw AlpacaException(frame.ambient_fault, AlpacaError::DriverException);
                return *frame.ambient_c;
            default:
                return frame.soc_c;
        }
    }

    // Only a heater reaches here: util::PowerPortSwitchDriver answers a write to a read-only (sensor) port
    // NotImplemented before it calls the wrapper.
    void set_value(std::size_t index, int value) {
        {
            std::lock_guard<std::mutex> io(io_mutex_);
            if (!sysfs_.write(pwm(index, "duty_cycle"), std::to_string(duty_ns(value)))) {
                throw AlpacaException(config_.heater_names[index] + ": the kernel refused the duty write",
                                      AlpacaError::DriverException);
            }
        }
        std::lock_guard<std::mutex> lock(mutex_);
        duties_[index] = value;
    }

private:
    static std::int64_t duty_ns(int percent) { return kPeriodNs / 100 * percent; }

    std::string pwm(std::size_t heater, const char* attr) const { return config_.pwm_chips[heater] + "/pwm0/" + attr; }

    // Takes a heater over at the level on its jack (decision 0021 rule 1: a connect changes no port), and leaves it
    // at the stock period with normal polarity. The jack's level is the duty the channel drives now: 0 while
    // disabled, and the complement of the duty while the polarity is inversed (the reset value after an export).
    // Under io_mutex_. Returns the duty in percent.
    int claim_heater(std::size_t i) {
        const std::string& name = config_.heater_names[i];
        if (!sysfs_.read(pwm(i, "enable"))) {
            // Not exported yet (the udev rule exports it at boot; this covers a missed event).
            if (!sysfs_.write(config_.pwm_chips[i] + "/export", "0") || !sysfs_.read(pwm(i, "enable"))) {
                throw AlpacaException(name + ": PWM channel " + config_.pwm_chips[i] +
                                          "/pwm0 is not available (is 99-skywatcher-synlink-pwm.rules installed?)",
                                      AlpacaError::NotConnected);
            }
        }
        const auto enable = parse_int(sysfs_.read(pwm(i, "enable")));
        const auto period = parse_int(sysfs_.read(pwm(i, "period")));
        const auto duty = parse_int(sysfs_.read(pwm(i, "duty_cycle")));
        const auto polarity = sysfs_.read(pwm(i, "polarity"));
        if (!enable || !period || !duty || !polarity) {
            throw AlpacaException(name + ": cannot read PWM channel " + config_.pwm_chips[i],
                                  AlpacaError::NotConnected);
        }
        int percent = 0;
        if (*enable == 1 && *period > 0) {
            double fraction = static_cast<double>(*duty) / static_cast<double>(*period);
            if (*polarity == "inversed") fraction = 1.0 - fraction;
            percent = static_cast<int>(std::lround(std::clamp(fraction, 0.0, 1.0) * 100.0));
        }
        if (*enable == 1 && *period == kPeriodNs && *polarity == "normal" && *duty == duty_ns(percent)) {
            return percent;
        }
        // A heater already running drops to 0 for this one write sequence (a few ms against the 2 s period): the
        // accepted cost of the kernel's ordering, not a change of the jack's steady level (decision 0021 rule 1).
        // The kernel refuses a period below the duty and a duty above the period, so: duty 0, period, polarity,
        // enable, then the duty to keep (checked on 6.18.43).
        const bool ok = sysfs_.write(pwm(i, "duty_cycle"), "0") &&
                        sysfs_.write(pwm(i, "period"), std::to_string(kPeriodNs)) &&
                        sysfs_.write(pwm(i, "polarity"), "normal") && sysfs_.write(pwm(i, "enable"), "1") &&
                        sysfs_.write(pwm(i, "duty_cycle"), std::to_string(duty_ns(percent)));
        if (!ok) {
            throw AlpacaException(name + ": cannot set up PWM channel " + config_.pwm_chips[i] +
                                      " (are its attributes writable by the gpio group?)",
                                  AlpacaError::NotConnected);
        }
        ALPACA_LOG_INFO(kLogCategory, name + " taken over at " + std::to_string(percent) + "%");
        return percent;
    }

    // On the poll thread, no driver lock held.
    SensorFrame probe() {
        std::lock_guard<std::mutex> io(io_mutex_);
        const auto scale = parse_double(sysfs_.read(config_.saradc + "/in_voltage_scale"));
        const auto input_raw = parse_int(sysfs_.read(config_.saradc + "/in_voltage1_raw"));
        const auto ntc_raw = parse_int(sysfs_.read(config_.saradc + "/in_voltage2_raw"));
        const auto soc = parse_int(sysfs_.read(config_.thermal_zone + "/temp"));
        if (!scale || !input_raw || !ntc_raw || !soc) {
            throw AlpacaException("SynLink sensor read failed", AlpacaError::DriverException);
        }
        SensorFrame frame;
        frame.input_volts = synlink_input_volts(static_cast<int>(*input_raw), *scale);
        frame.ambient_c = synlink_ntc_celsius(static_cast<int>(*ntc_raw));
        if (!frame.ambient_c) {
            frame.ambient_fault = *ntc_raw >= kNoProbeRaw
                                      ? "The SynLink sensor port has no temperature probe, or one colder "
                                        "than about -10 degC"
                                      : "The SynLink sensor port reads shorted";
        }
        frame.soc_c = static_cast<double>(*soc) / 1000.0;
        return frame;
    }

    const SynlinkSwitchConfig config_;
    std::unique_ptr<RealSynlinkSysfs> owned_;
    SynlinkSysfs& sysfs_;
    util::TaskClock& clock_;
    // When the sensor poll was lost, on the task clock (decision 0009 rule 3); consumed by the next open().
    util::LinkLostStamp link_lost_at_;
    util::OperationGeneration generation_;
    std::mutex io_mutex_;
    mutable std::mutex mutex_;
    bool open_ = false;
    std::array<int, kHeaterCount> duties_{};
    // Last: destroyed first, so its poll body joins while the sysfs and the mutexes are alive.
    mutable util::PolledState<SensorFrame> state_;
};

util::PowerPortProfile synlink_profile(const SynlinkSwitchConfig& config, util::PowerPortProfile profile = {}) {
    profile.name = "Sky-Watcher SynLink";
    profile.description = "Sky-Watcher SynLink dew heaters and sensors (" + config.pwm_chips[0] + ", " +
                          config.pwm_chips[1] + ", " + config.saradc + ")";
    profile.driver_info = "AlpacaCore Sky-Watcher SynLink Switch";
    profile.unique_id_prefix = "SkyWatcher_SynLink_";
    profile.log_category = kLogCategory;
    profile.not_connected_message = "SynLink switch not connected";
    profile.destruction_warning = "Error during SynLink switch destruction: ";
    profile.power_on_state = config.power_on_state;
    const std::array<const char*, kHeaterCount> jacks{"port 11, nearer the power input", "port 12"};
    for (std::size_t i = 0; i < kHeaterCount; ++i) {
        util::PowerPortProfilePort port;
        port.name = config.heater_names[i];
        port.description =
            std::string("SynLink dew heater (") + jacks[i] + ", " + util::power_port_mode_text(true) + ")";
        port.range_error = "Switch value out of range [0,100]";
        port.pwm_enabled = true;
        profile.ports.push_back(std::move(port));
    }
    auto sensor = [&](std::string name, std::string description, const util::PowerPortReadingRange& range) {
        util::PowerPortProfilePort port;
        port.name = std::move(name);
        port.description = std::move(description);
        port.range_error = "Switch value out of range";
        port.writable = false;
        port.has_line = false;
        port.reading = range;
        profile.ports.push_back(std::move(port));
    };
    sensor("Input Voltage", "12 V input voltage (V, read-only)", {0.0, 30.0, 0.01});
    sensor("Ambient Temperature", "Temperature probe on the sensor port, 10k NTC (degC, read-only)",
           {kProbeMinC, kProbeMaxC, 0.01});
    sensor("SoC Temperature", "RK3566 SoC temperature (degC, read-only)", {-40.0, 125.0, 0.01});
    return profile;
}

}  // namespace

std::optional<double> synlink_ntc_celsius(int raw) {
    if (raw >= kNoProbeRaw || raw <= kShortedRaw) return std::nullopt;
    const double r = 10000.0 * raw / (kAdcMax - raw);
    const double inv_t = 1.0 / 298.15 + std::log(r / 10000.0) / 3950.0;
    return 1.0 / inv_t - 273.15;
}

double synlink_input_volts(int raw, double scale_mv) { return raw * scale_mv / 1000.0 * kInputDivider; }

std::unique_ptr<SwitchDriver> create_synlink_switch(int device_number, const SynlinkSwitchConfig& config) {
    return std::make_unique<util::PowerPortSwitchDriver<SynlinkPorts>>(device_number, synlink_profile(config), config,
                                                                       std::make_unique<RealSynlinkSysfs>(),
                                                                       util::default_task_clock());
}

std::unique_ptr<SwitchDriver> create_synlink_switch(int device_number, const SynlinkSwitchConfig& config,
                                                    SynlinkSysfs& sysfs, util::TaskClock& clock) {
    return std::make_unique<util::PowerPortSwitchDriver<SynlinkPorts>>(device_number, synlink_profile(config), config,
                                                                       sysfs, clock);
}

}  // namespace alpacacore::vendor::skywatcher
