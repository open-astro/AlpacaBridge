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

#include <alpacacore/alpaca_errors.h>
#include <alpacacore/async_connectable.h>
#include <alpacacore/util/async_operation.h>
#include <alpacacore/util/auto_detect.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_by_id_scan.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/vendor/svbony/svbony_sv241_protocol_wrapper.h>
#include <alpacacore/vendor/svbony/svbony_sv241_switch_driver.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#ifndef _WIN32
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#endif

namespace alpacacore::vendor::svbony {

namespace {

constexpr const char* kLog = "SVBONY SV241";

// The vendor driver polls every 60 s and does a live exchange on every read; a poll every 2 s keeps the served
// state fresh without a client read ever touching the wire (decision 0016), the cadence of the other polled serial
// drivers (the ECCO, the Celestron dew heater). One poll is six short exchanges.
constexpr std::chrono::seconds kPollInterval{2};
// Decision 0009 rule 1: three failed polls in a row latch the fault.
constexpr int kFailuresToLatch = 3;
// The connect handshake: a box that is silent, or answers with something that is not an SV241 reply, gets this
// many tries; one that prints ESP32 boot text gets up to kBootAttempts (the vendor driver tries 10 times).
constexpr int kSilentAttempts = 2;
constexpr int kBootAttempts = 10;
// Status reads after a write before the driver gives up on seeing it applied.
constexpr int kReadbackAttempts = 3;
// Connect readings after a restart while the sensors still send their start-up placeholders, one every 0.5 s: about
// kSv241Warmup in all. Past them the connect completes with what the box reads.
constexpr int kWarmupAttempts = 30;
// The box is rated 12 V in (10 A, 15 A overcurrent trip). Its switched DC and dew heater outputs pass the input
// through, so a supply above kOverVoltage reaches the connected equipment: the driver warns once, and again only
// after the input has been back at or below kOverVoltageCleared. The served range stays a plausibility limit
// (0..30 V), so a wrong supply is shown, not refused.
constexpr double kOverVoltage = 15.0;
constexpr double kOverVoltageCleared = 14.5;

// Switch ids. The outputs first, in the box's channel order, then the read-only readings.
enum Sv241SwitchId : std::uint8_t {
    kDc1 = 0,
    kDc2 = 1,
    kDc3 = 2,
    kDc4 = 3,
    kDc5 = 4,
    kUsbC12 = 5,  // vendor "DC6"
    kUsb35 = 6,   // vendor "DC7"
    kAdjustable = 7,
    kPwm1 = 8,
    kPwm2 = 9,
    kInputVoltage = 10,
    kPower = 11,
    kAmbientTemp = 12,
    kHumidity = 13,
    kDewPoint = 14,
    kLensTemp = 15,
    kSwitchCount = 16,
};

struct SwitchInfo {
    const char* name;
    const char* description;
    double min;
    double max;
    double step;
    bool writable;
};

constexpr double kTempMin = -273.15;
constexpr double kTempMax = 150.0;

// Sensor ranges are wide bounds, so every reading the box can send sits in [Min, Max] (ConformU checks it); a reading
// outside them is noise and is refused rather than served. The lens temperature with no probe plugged in reads far
// below zero (raw 0 is -255.5 degC); TODO(svbony): read what an unplugged probe sends on the rig.
constexpr std::array<SwitchInfo, kSwitchCount> kSwitches{{
    {"DC1", "12 V output DC1 (6 A max)", 0.0, 1.0, 1.0, true},
    {"DC2", "12 V output DC2 (6 A max)", 0.0, 1.0, 1.0, true},
    {"DC3", "12 V output DC3 (6 A max)", 0.0, 1.0, 1.0, true},
    {"DC4", "12 V output DC4 (6 A max)", 0.0, 1.0, 1.0, true},
    {"DC5", "12 V output DC5 (6 A max)", 0.0, 1.0, 1.0, true},
    {"USB-C + USB1-2", "5 V power to the USB-C port and USB ports 1-2 (the vendor's DC6)", 0.0, 1.0, 1.0, true},
    {"USB3-5", "5 V power to USB ports 3-5 (the vendor's DC7)", 0.0, 1.0, 1.0, true},
    {"Adjustable output", "Adjustable output, 0 to 15.3 V in 0.1 V steps; 0 is off and SetSwitch(true) sets 15.3 V",
     0.0, kSv241AdjustableMaxVolts, kSv241AdjustableServedStep, true},
    // PWM1 is the box's automatic dew heater: the stock firmware sets it from the dew point and ignores every write
    // (rig, 2026-12-09), so it is served read-only.
    {"Dew heater PWM1",
     "Dew heater output PWM1, 0 (off) to 253 (full power), set by the box's automatic dew control (read-only)", 0.0,
     kSv241RawMax, 1.0, false},
    {"Dew heater PWM2", "Dew heater output PWM2, 0 (off) to 253 (full power)", 0.0, kSv241RawMax, 1.0, true},
    {"Input voltage",
     "Input voltage (V, read-only). The box is rated 12 V; its DC and dew heater outputs pass the input through", 0.0,
     30.0, 0.01, false},
    // 450 W is 30 V times the box's 15 A overcurrent trip: a plausibility limit, not a rating.
    {"Power", "Power drawn from the input (W, read-only; the vendor's calibration). The box is rated 10 A", 0.0, 450.0,
     0.01, false},
    {"Ambient temperature", "Ambient temperature (degC, read-only)", kTempMin, kTempMax, 0.01, false},
    {"Ambient humidity", "Ambient relative humidity (%, read-only)", 0.0, 100.0, 0.01, false},
    {"Dew point", "Dew point from the ambient temperature and humidity (degC, read-only)", kTempMin, kTempMax, 0.01,
     false},
    {"Lens temperature", "Lens probe temperature (degC, read-only)", kTempMin, kTempMax, 0.01, false},
}};

// A humidity sensor reads a little over 100 % near saturation; up to this much is served as 100.
constexpr double kHumidityOvershoot = 105.0;

std::optional<double> dew_point_c(double temperature_c, double humidity) {
    if (!std::isfinite(temperature_c) || !std::isfinite(humidity) || humidity <= 0.0) return std::nullopt;
    // Magnus formula, Sonntag 1990 constants (the WMO's).
    constexpr double a = 17.62;
    constexpr double b = 243.12;
    const double gamma = std::log(std::min(humidity, 100.0) / 100.0) + a * temperature_c / (b + temperature_c);
    return b * gamma / (a - gamma);
}

bool raw_port_looks_like_candidate(const std::string& port_path, const std::filesystem::path& tty_class) {
    auto descriptor = util::read_raw_tty_usb_descriptor(port_path, tty_class);
    return descriptor && util::usb_tty_descriptor_matches(*descriptor, sv241_usb_tokens());
}

// The restarts the auto-detect probe caused, by port, kept for the Connect that follows the scan: the probe has no
// driver to tell, and that Connect then opens a parked port quietly. Each scan starts a new set, so a record no Connect
// took lasts until the next scan, not for the life of the process. On the rig (2026-12-09) the probe's restart came
// 190 ms before the Connect's first reading, which was all start-up placeholders. Maps the port to the banner, or ""
// when none was read.
struct ProbeRestarts {
    std::mutex mutex;
    std::map<std::string, std::string> banners;
};

ProbeRestarts& probe_restarts() {
    static ProbeRestarts restarts;
    return restarts;
}

std::string port_key(const std::string& port) {
    std::error_code ec;
    auto resolved = std::filesystem::canonical(port, ec).string();
    return ec ? port : resolved;
}

void clear_probe_restarts() {
    auto& r = probe_restarts();
    std::lock_guard<std::mutex> lock(r.mutex);
    r.banners.clear();
}

void record_probe_restart(const std::string& port, const std::string& banner) {
    auto& r = probe_restarts();
    std::lock_guard<std::mutex> lock(r.mutex);
    r.banners[port_key(port)] = banner;
}

std::optional<std::string> take_probe_restart(const std::string& port) {
    auto& r = probe_restarts();
    std::lock_guard<std::mutex> lock(r.mutex);
    const auto it = r.banners.find(port_key(port));
    if (it == r.banners.end()) return std::nullopt;
    auto banner = std::move(it->second);
    r.banners.erase(it);
    return banner;
}

}  // namespace

const std::vector<std::string>& sv241_usb_tokens() {
    // The rig's SV241 Pro (2026-12-09): a WCH CH340, 1a86:7523, product "USB Serial", no USB serial number, behind the
    // box's own hub (VIA VL817 2109:2817, then a Terminus 1a40:0101, port 4); by-id usb-1a86_USB_Serial-if00-port0.
    // Other CH340 devices are refused by the probe.
    static const std::vector<std::string> tokens{"1a86", "CH340"};
    return tokens;
}

bool probe_sv241_port(const std::string& port_path, util::TaskClock& clock) {
#ifndef _WIN32
    std::string error;
    Sv241Boot boot;
    // The probe parks the port at B0 too, so the connect that follows a scan does not restart the box again. A port
    // that answers nothing gets no second, forced restart here: it may well be another CH340 device.
    util::SerialLink link = open_sv241_link(port_path, util::SerialClaimKind::Probe, &boot, &error);
    if (!link) {
        ALPACA_LOG_DEBUG(kLog, "Probe skipped " + port_path + ": " + error);
        return false;
    }
    if (boot.reset) {
        ALPACA_LOG_INFO(kLog, "Probing " + port_path + " restarted the device on it" +
                                  (boot.banner.empty() ? std::string() : " (" + boot.banner + ")"));
        record_probe_restart(port_path, boot.banner);
    }
    int silent = 0;
    for (int attempt = 0; attempt < kBootAttempts && silent < kSilentAttempts; ++attempt) {
        const auto ex = sv241_exchange(link, Sv241Command::InputVoltage, kSv241ValueReplyLength);
        if (ex.dead) return false;
        if (ex.reply) return true;
        if (!ex.boot_text) {
            if (!ex.noise.empty()) return false;  // something answered, and it is not an SV241
            ++silent;
            continue;
        }
        clock.sleep_for(kSv241BootRetry);
    }
    return false;
#else
    (void)port_path;
    (void)clock;
    return false;
#endif
}

std::vector<Sv241PortInfo> enumerate_sv241_ports(const catalog::AttachedDeviceRoots& roots, util::TaskClock& clock) {
    clear_probe_restarts();
    struct Candidate {
        std::string path;
        std::string name;
        bool held = false;
    };
    std::vector<Candidate> candidates;
    std::set<std::string> seen;
    auto add_candidate = [&candidates](const std::string& path, const std::string& name) {
        switch (util::serial_candidate_use(path, kSv241SerialOwner)) {
            case util::SerialCandidateUse::HeldByOther:
                ALPACA_LOG_DEBUG(kLog, "Scan skipped " + path + ": another connected device holds it");
                return;
            case util::SerialCandidateUse::HeldBySibling:
                candidates.push_back({path, name, true});
                return;
            case util::SerialCandidateUse::Free:
                candidates.push_back({path, name, false});
                return;
        }
    };
    const auto& tokens = sv241_usb_tokens();
    if (util::path_exists(roots.serial_by_id)) {
        for (const auto& sym : util::list_serial_by_id(roots.serial_by_id)) {
            const bool is_candidate = std::any_of(tokens.begin(), tokens.end(), [&sym](const std::string& t) {
                return sym.name.find(t) != std::string::npos;
            });
            if (!is_candidate) continue;
            std::error_code ec;
            const std::string resolved = std::filesystem::canonical(sym.path, ec).string();
            if (ec || !seen.insert(resolved).second) continue;
            add_candidate(resolved, sym.name);
        }
    }
    for (const char* prefix : {"ttyUSB", "ttyACM"}) {
        for (int i = 0; i < 10; ++i) {
            const std::filesystem::path port = roots.dev / (prefix + std::to_string(i));
            if (!util::path_exists(port)) continue;
            std::error_code ec;
            const std::string resolved = std::filesystem::canonical(port, ec).string();
            if (ec || seen.count(resolved) != 0) continue;
            if (!raw_port_looks_like_candidate(resolved, roots.tty_class)) continue;
            seen.insert(resolved);
            add_candidate(resolved, "");
        }
    }

    // Probe concurrently (issue #218): a port that is not an SV241 costs the whole reply wait.
    std::vector<char> found(candidates.size(), 0);
    std::vector<std::thread> workers;
    workers.reserve(candidates.size());
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        if (candidates[i].held) continue;
        ALPACA_LOG_INFO(kLog, "Probing " + candidates[i].path + " for an SVBONY SV241...");
        workers.emplace_back(
            [&found, &candidates, &clock, i] { found[i] = probe_sv241_port(candidates[i].path, clock) ? 1 : 0; });
    }
    for (auto& w : workers) w.join();

    std::vector<Sv241PortInfo> results;
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        const auto& c = candidates[i];
        if (c.held) {
            ALPACA_LOG_INFO(kLog, "Counted " + c.path + " without probing: a connected SV241 holds it");
            results.push_back({c.path, c.name, true});
            continue;
        }
        if (!found[i]) continue;
        ALPACA_LOG_INFO(kLog, "Found an SVBONY SV241 on " + c.path);
        results.push_back({c.path, c.name, false});
    }
    return results;
}

Sv241ConnectionConfig resolve_sv241_by_index(int index, const catalog::AttachedDeviceRoots& roots,
                                             util::TaskClock& clock) {
    const auto ports = enumerate_sv241_ports(roots, clock);
    if (ports.empty()) {
        throw AlpacaException(util::serial_auto_detect_failed_message("SVBONY SV241"), AlpacaError::NotConnected);
    }
    if (index < 0 || index >= static_cast<int>(ports.size())) {
        throw AlpacaException("SVBONY SV241 index " + std::to_string(index) + " out of range (detected " +
                                  std::to_string(ports.size()) + ")",
                              AlpacaError::InvalidValue);
    }
    Sv241ConnectionConfig config;
    config.serial_port = ports[static_cast<std::size_t>(index)].port_path;
    ALPACA_LOG_INFO(kLog, "Auto-detected an SVBONY SV241 at " + config.serial_port);
    return config;
}

namespace {

/**
 * The SV241 Switch driver. Locks, in order: transition_mutex_ (whole Connect/Disconnect) -> io_mutex_ (the wire; the
 * per-link I/O lock of decision 0016) -> data_mutex_ (the reading, the fault latch; a leaf). A getter takes
 * data_mutex_ only and never waits on the wire. A poll and a write commit what they read while they still hold
 * io_mutex_, so an older poll reading can never land after a write's read-back.
 */
class Sv241SwitchDriver final : public SwitchDriver, protected alpacacore::AsyncConnectable {
public:
    ALPACA_EXPOSE_CONNECT_ERROR()

    Sv241SwitchDriver(int device_number, Sv241ConnectionConfig config,
                      util::ConnectionResolver<Sv241ConnectionConfig> resolver, util::TaskClock& clock)
        : AsyncConnectable(kLog),
          device_number_(device_number),
          config_(std::move(config)),
          resolver_(std::move(resolver)),
          clock_(clock),
          poll_op_("SV241 poll", poll_generation_, clock) {
        for (std::size_t i = 0; i < kSwitches.size(); ++i) switch_names_[i] = kSwitches[i].name;
    }

    ~Sv241SwitchDriver() override {
        shutdown_connection();  // first: joins the in-flight connect task (base contract)
        stop_polling();
        std::lock_guard<std::mutex> io(io_mutex_);
        close_link_locked();
    }

    Sv241SwitchDriver(const Sv241SwitchDriver&) = delete;
    Sv241SwitchDriver& operator=(const Sv241SwitchDriver&) = delete;
    Sv241SwitchDriver(Sv241SwitchDriver&&) = delete;
    Sv241SwitchDriver& operator=(Sv241SwitchDriver&&) = delete;

    // --- Common Alpaca device interface ---

    int get_device_number() const override { return device_number_; }

    std::string get_name() const override { return "SVBONY SV241 Pro"; }

    DeviceType get_device_type() const override { return DeviceType::Switch; }

    std::string fallback_unique_id() const override { return "SVBONY_SV241_" + std::to_string(device_number_); }

    std::string get_description() const override {
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (port_.empty()) return "SVBONY SV241 Pro power box (USB serial, 115200 baud)";
        return "SVBONY SV241 Pro power box on " + port_ + (firmware_.empty() ? "" : ", firmware " + firmware_);
    }

    std::string get_driver_info() const override { return "AlpacaCore SVBONY SV241 Switch Driver"; }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    int get_interface_version() const override { return 3; }

    bool get_connected() const override { return connected_.load(); }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    // Decision 0009 rule 5: the loss reason, else the latched fault; kept until the next Connect or Disconnect.
    std::string get_link_fault() const override {
        std::lock_guard<std::mutex> lock(data_mutex_);
        return lost_reason_.empty() ? link_health_.fault() : lost_reason_;
    }

    void set_connected(bool connected) override {
        std::lock_guard<std::mutex> transition(transition_mutex_);  // #528
        if (!connected && record_disconnect_if_connect_in_flight(connected_.load())) return;
        if (connected && consume_pending_disconnect(connected_.load())) return;
        if (connected) {
            if (connected_.load()) return;
            connect_locked();
        } else {
            disconnect_locked();
        }
    }

    // --- Switch interface ---

    int get_max_switch() const override { return kSwitchCount; }

    bool get_can_write(int id) const override { return connected_info(id).writable; }

    bool get_can_async(int id) const override {
        info(id);
        require_connected();
        return false;  // a write is applied and read back before it returns
    }

    bool get_switch(int id) const override { return get_switch_value(id) > info(id).min; }

    void set_switch(int id, bool state) override {
        const auto& i = info(id);
        set_switch_value(id, state ? i.max : i.min);
    }

    void set_async(int id, bool /*state*/) override {
        info(id);
        require_connected();
        throw AlpacaException("SetAsync is not supported: CanAsync is false", AlpacaError::MethodNotImplemented);
    }

    double get_switch_value(int id) const override {
        info(id);
        std::lock_guard<std::mutex> lock(data_mutex_);
        return value_locked(id, require_serving_locked());
    }

    void set_switch_value(int id, double value) override {
        // InvalidValue precedes the connection check: every range is static (kSwitches).
        const auto& i = info(id);
        if (!std::isfinite(value) || value < i.min || value > i.max) {
            throw AlpacaException(
                "Switch " + std::to_string(id) + " value must be from " + number(i.min) + " to " + number(i.max),
                AlpacaError::InvalidValue);
        }
        require_connected();
        if (!i.writable) {
            throw AlpacaException("Switch " + std::to_string(id) + " (" + i.name + ") is read-only",
                                  AlpacaError::NotImplemented);
        }
        write_output(id, value);
    }

    void set_async_value(int id, double /*value*/) override {
        info(id);
        require_connected();
        throw AlpacaException("SetAsyncValue is not supported: CanAsync is false", AlpacaError::MethodNotImplemented);
    }

    bool get_state_change_complete(int id) const override {
        info(id);
        require_connected();
        return true;
    }

    std::string get_switch_name(int id) const override {
        info(id);
        std::lock_guard<std::mutex> lock(data_mutex_);
        require_connected_locked();
        return switch_names_[static_cast<std::size_t>(id)];
    }

    // Kept for this server run only: the box stores no names.
    void set_switch_name(int id, const std::string& name) override {
        info(id);
        std::lock_guard<std::mutex> lock(data_mutex_);
        require_connected_locked();
        switch_names_[static_cast<std::size_t>(id)] = name;
    }

    std::string get_switch_description(int id) const override { return connected_info(id).description; }

    double get_min_switch_value(int id) const override { return info(id).min; }

    double get_max_switch_value(int id) const override { return info(id).max; }

    double get_switch_step(int id) const override { return info(id).step; }

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return link_lost_at_.consume();
    }

    void set_poll_spawn_for_testing(std::function<std::thread(std::function<void()>)> spawn) {
        poll_op_.set_spawn_for_testing(std::move(spawn));
    }

private:
    static const SwitchInfo& info(int id) {
        if (id < 0 || id >= kSwitchCount) {
            throw AlpacaException(
                "Switch id " + std::to_string(id) + " is out of range (0 to " + std::to_string(kSwitchCount - 1) + ")",
                AlpacaError::InvalidValue);
        }
        return kSwitches[static_cast<std::size_t>(id)];
    }

    // The other members answer NotConnected while disconnected. MaxSwitch and each switch's range and step do not:
    // they are static (kSwitches), and SetSwitchValue checks the range before the connection.
    const SwitchInfo& connected_info(int id) const {
        const auto& i = info(id);
        require_connected();
        return i;
    }

    static std::string number(double v) {
        char buf[32];
        std::snprintf(buf, sizeof(buf), "%g", v);
        return buf;
    }

    // --- Connect and Disconnect, under transition_mutex_ ---

    void connect_locked() {
        // Decision 0009 rule 4: only this Connect relinks a lost link. Join the poll that lost it first.
        stop_polling();
        {
            std::lock_guard<std::mutex> io(io_mutex_);
            close_link_locked();
        }
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            link_health_.reset();
            lost_reason_.clear();
        }
        (void)link_lost_at_.consume();  // the relink consumes the loss stamp (rule 3)
        util::connect_resolved(
            config_, resolved_, resolver_,
            [this](const Sv241ConnectionConfig& cfg) {
                try {
                    open_and_identify(cfg.serial_port);
                } catch (const AlpacaException& e) {
                    // Only a vanished node, or a port another kind of device now holds (#1202), is stale; a box that
                    // missed a reply on a present port is not, and must not start a scan.
                    if (util::serial_endpoint_stale(cfg.serial_port)) {
                        throw util::StaleEndpoint(e.what(), e.error_code());
                    }
                    throw;
                }
            },
            kLog);
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            port_ = config_.serial_port;
        }
        connected_.store(true);
        try {
            start_polling();
        } catch (...) {
            connected_.store(false);
            clear_state();
            std::lock_guard<std::mutex> io(io_mutex_);
            close_link_locked();
            throw;
        }
        ALPACA_LOG_INFO(kLog, "Connected to the SVBONY SV241 on " + config_.serial_port);
    }

    void disconnect_locked() {
        stop_polling();
        connected_.store(false);
        clear_state();  // state first, then the close (a throwing close cannot leave it half-connected)
        std::lock_guard<std::mutex> io(io_mutex_);
        close_link_locked();
    }

    void clear_state() {
        std::lock_guard<std::mutex> lock(data_mutex_);
        reading_.reset();
        link_health_.reset();  // rule 5: the kept fault text ends at the Disconnect
        lost_reason_.clear();
        port_.clear();
    }

    // Opens the port and takes one full reading, which is committed. Sends only reads. Any throw leaves the port
    // closed. The open restarts the box only when the port's saved speed is not B0 (open_sv241_link()); a box that
    // does not answer a quiet open is restarted once. After a restart the connect waits, bounded, for the sensors to
    // send real values.
    void open_and_identify(const std::string& port) {
        std::lock_guard<std::mutex> io(io_mutex_);
#ifndef _WIN32
        std::string error;
        Sv241Boot boot;
        link_ = open_sv241_link(port, util::SerialClaimKind::Link, &boot, &error);
        if (!link_) throw AlpacaException(error, AlpacaError::NotConnected);
        note_restart(port, boot,
                     "when its port was opened (the port was last used by another program, or the box was "
                     "just plugged in)");
        // A probe restart is taken even when this open restarted the box again: the record is stale either way.
        if (auto probed = take_probe_restart(port); probed && !boot.reset) {
            boot.reset = true;
            boot.banner = std::move(*probed);
            note_restart(port, boot, "when auto-detect probed its port");
        }
        bool restarted = boot.reset;
        bool reset_tried = boot.reset;
        std::string last_noise;
        int silent = 0;
        int boots = 0;
        int warmups = 0;
        std::optional<Sv241Reading> reading;
        while (!reading) {
            const Sv241ReadAll read = sv241_read_all(link_);
            if (read.dead) {
                close_link_locked();
                throw AlpacaException("The SV241's port " + port + " went away during the connect (errno " +
                                          std::to_string(read.err) + ")",
                                      AlpacaError::NotConnected);
            }
            if (read.reading) {
                if ((restarted || climate_startup(*read.reading)) && read.reading->any_startup() &&
                    warmups < kWarmupAttempts) {
                    if (warmups++ == 0) {
                        ALPACA_LOG_INFO(kLog, "The SV241 on " + port + " is starting its sensors; waiting for them");
                    }
                    clock_.sleep_for(kSv241WarmupRetry);
                    continue;
                }
                reading = read.reading;
                continue;
            }
            if (read.boot_text && ++boots < kBootAttempts) {
                // The box is starting (it was just powered): the vendor driver waits it out.
                restarted = true;
                ALPACA_LOG_INFO(kLog, "The SV241 on " + port + " is booting; trying again");
                clock_.sleep_for(kSv241BootRetry);
                continue;
            }
            // INFO, not WARN: a Connect that fails is logged once, at ERROR, by AsyncConnectable.
            ALPACA_LOG_INFO(kLog, "Handshake on " + port + " failed: " + read.failure);
            last_noise = read.failure;
            if (++silent < kSilentAttempts) continue;
            if (reset_tried) break;
            // A quiet open that gets no answer: another program left the port at B0 with the CH340 at another rate,
            // or the box has hung. One restart settles both.
            reset_tried = true;
            silent = 0;
            const Sv241Boot forced = sv241_reset(link_);
            if (forced.dead || forced.err != 0) {
                close_link_locked();
                throw AlpacaException(
                    "The SV241's port " + port + " failed while the box restarted: " + util::errno_string(forced.err),
                    AlpacaError::NotConnected);
            }
            note_restart(port, forced, "because it did not answer");
            restarted = true;
            if (!forced.banner.empty()) boot.banner = forced.banner;
        }
        if (!reading) {
            close_link_locked();
            throw AlpacaException(
                "No SVBONY SV241 answered on " + port + " (" + last_noise +
                    "). Check the box's USB cable and power, and that no other program has its port open.",
                AlpacaError::NotConnected);
        }
        link_.clear_loss();  // a hangup the retries absorbed is not a loss
        const auto now = clock_.now();
        std::lock_guard<std::mutex> lock(data_mutex_);
        reading_ = *reading;
        box_starting_ = looks_restarted(*reading);
        for (std::size_t i = 0; i < startup_since_.size(); ++i) {
            startup_since_[i] = reading->startup[i] ? std::optional(now) : std::nullopt;
        }
        if (!boot.banner.empty()) firmware_ = boot.banner;
        over_voltage_ = false;
        log_input_change(note_input_locked(*reading));
#else
        (void)port;
        throw AlpacaException("The SVBONY SV241 driver is Linux-only", AlpacaError::DriverException);
#endif
    }

#ifndef _WIN32
    static void note_restart(const std::string& port, const Sv241Boot& boot, const std::string& why) {
        if (!boot.reset) return;
        ALPACA_LOG_WARN(kLog, "The SV241 on " + port + " restarted " + why +
                                  (boot.banner.empty() ? std::string() : " (firmware " + boot.banner + ")") +
                                  "; its outputs are at their power-on state");
    }
#endif

    void close_link_locked() {
#ifndef _WIN32
        link_.close();  // releases TIOCEXCL and the registry claim; a no-op once closed
        link_.clear_loss();
#endif
    }

    // The over-voltage warning's edge, for log_input_change(): a message when the input crosses kOverVoltage upwards or
    // falls back to kOverVoltageCleared, nothing otherwise. A start-up placeholder (0 V) is no reading of the input.
    struct InputChange {
        bool warn = false;  // WARN when the input went over kOverVoltage, INFO when it came back
        std::string text;
    };

    std::optional<InputChange> note_input_locked(const Sv241Reading& r) {
        if (r.startup[static_cast<std::size_t>(Sv241Sensor::InputVoltage)]) return std::nullopt;
        const double volts = r.input_volts;
        if (!over_voltage_ && volts > kOverVoltage) {
            over_voltage_ = true;
            return InputChange{true, "The SV241's input reads " + number(volts) +
                                         " V, above its 12 V rating: its DC and dew heater outputs pass this voltage "
                                         "to the equipment on them. Check the power supply."};
        }
        if (over_voltage_ && volts <= kOverVoltageCleared) {
            over_voltage_ = false;
            return InputChange{false, "The SV241's input is back at " + number(volts) + " V"};
        }
        return std::nullopt;
    }

    static void log_input_change(const std::optional<InputChange>& change) {
        if (!change) return;
        if (change->warn) {
            ALPACA_LOG_WARN(kLog, change->text);
        } else {
            ALPACA_LOG_INFO(kLog, change->text);
        }
    }

    // --- The wire ---

    // One full reading under the I/O lock, committed under it. A hangup or a loss errno is a lost link at once
    // (decision 0009 rule 2): NotConnected is thrown. Any other failure is DriverException with the reason.
    void poll_once() {
        require_connected();  // at once, not after a write holding the I/O lock
        std::lock_guard<std::mutex> io(io_mutex_);
#ifndef _WIN32
        require_connected();  // again under the I/O lock, where Connected implies an open link
        const Sv241ReadAll read = sv241_read_all(link_);
        if (read.dead) lose_link_locked("SVBONY SV241 serial link lost (errno " + std::to_string(read.err) + ")");
        if (!read.reading) throw AlpacaException("SVBONY SV241: " + read.failure, AlpacaError::DriverException);
        bool restored = false;
        bool restarted = false;
        std::optional<InputChange> input_change;
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            if (!connected_.load()) return;
            input_change = note_input_locked(*read.reading);
            // reading_ has its placeholders merged away, so the box's own last reading decides: one warning per
            // restart, not one per poll of its warm-up.
            const bool starting = looks_restarted(*read.reading);
            restarted = starting && !box_starting_;
            box_starting_ = starting;
            reading_ = merge_startup_locked(*read.reading, clock_.now());
            restored = link_health_.on_reply();
        }
        if (restored) ALPACA_LOG_INFO(kLog, "SV241 restored: the poll answered again");
        log_input_change(input_change);
        if (restarted) {
            ALPACA_LOG_WARN(kLog,
                            "The SV241 seems to have restarted: its sensors read their start-up values. Its "
                            "outputs may be at their power-on state.");
        }
#endif
    }

    // A validated write: the Set request, then Status reads until the box shows it, all under the I/O lock.
    void write_output(int id, double value) {
        std::uint8_t channel = 0;
        int raw = 0;
        if (id < kSv241SwitchedPorts) {
            channel = static_cast<std::uint8_t>(id);
            raw = value > 0.0 ? 0xFF : 0x00;
        } else if (id == kAdjustable) {
            channel = kSv241AdjustableChannel;
            raw = sv241_adjustable_raw(value);
        } else {
            channel = kSv241Pwm2Channel;  // the only writable heater: PWM1 is read-only
            raw = static_cast<int>(std::clamp<long>(std::lround(value), 0, kSv241RawMax));
        }
        auto applied = [id, raw](const Sv241Outputs& o) {
            if (id < kSv241SwitchedPorts) return o.ports[static_cast<std::size_t>(id)] == (raw != 0);
            if (id == kAdjustable) return o.adjustable_raw == raw;
            return o.pwm2_raw == raw;
        };

        std::lock_guard<std::mutex> io(io_mutex_);
#ifndef _WIN32
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            require_serving_locked();
        }
        const Sv241Exchange sent = sv241_send_set(link_, channel, static_cast<std::uint8_t>(raw));
        if (sent.dead) lose_link_locked("SVBONY SV241 serial link lost (errno " + std::to_string(sent.err) + ")");
        if (sent.err != 0) {
            throw AlpacaException(
                "SVBONY SV241: writing switch " + std::to_string(id) + " failed: " + util::errno_string(sent.err),
                AlpacaError::DriverException);
        }
        std::optional<Sv241Outputs> seen;
        for (int attempt = 0; attempt < kReadbackAttempts; ++attempt) {
            if (attempt != 0) clock_.sleep_for(kSv241ReadbackRetry);
            const Sv241Exchange status = sv241_read_status(link_);
            if (status.dead) {
                lose_link_locked("SVBONY SV241 serial link lost (errno " + std::to_string(status.err) + ")");
            }
            const auto outputs = status.reply ? sv241_parse_status(*status.reply) : std::nullopt;
            if (!outputs) continue;
            seen = outputs;
            if (applied(*outputs)) break;
        }
        if (seen) {
            std::lock_guard<std::mutex> lock(data_mutex_);
            if (reading_) reading_->outputs = *seen;
        }
        if (!seen) {
            throw AlpacaException(
                "SVBONY SV241: switch " + std::to_string(id) + " was sent, but the box did not answer the read-back",
                AlpacaError::DriverException);
        }
        if (!applied(*seen)) {
            throw AlpacaException("SVBONY SV241: switch " + std::to_string(id) +
                                      " was sent, but the box still reports " + number(output_value(id, *seen)),
                                  AlpacaError::DriverException);
        }
#else
        (void)channel;
        (void)applied;
        throw AlpacaException("SVBONY SV241 not connected", AlpacaError::NotConnected);
#endif
    }

    // Caller holds io_mutex_. Decision 0009 rule 3: Connected false, the port released, the reason kept for
    // get_link_fault() (rule 5) and the loss stamped once on the task clock. Only a loss while connected is kept.
    [[noreturn]] void lose_link_locked(const std::string& reason) {
        close_link_locked();
        bool was_connected = false;
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            was_connected = connected_.exchange(false);
            if (was_connected) lost_reason_ = reason;
            reading_.reset();
        }
        if (was_connected) link_lost_at_.note(clock_.now());
        ALPACA_LOG_ERROR(kLog, reason + "; port released, Connected is false until the client connects again");
        throw AlpacaException(reason, AlpacaError::NotConnected);
    }

    // --- The poll (decision 0006 rule 1: a slot body; set_connected() runs under transition_mutex_) ---

    void start_polling() {
        poll_op_.start([this](util::OperationContext& ctx) { poll_loop(ctx); });
    }

    void stop_polling() { poll_op_.cancel_all_and_join(); }

    void poll_loop(util::OperationContext& ctx) {
        while (ctx.wait_for(kPollInterval)) {
            std::string failure;
            try {
                poll_once();
            } catch (const AlpacaException& e) {
                if (e.error_code() == AlpacaError::NotConnected) return;  // lost: only a Connect starts another poll
                failure = e.what();
            }
            if (ctx.stop_reason() != util::StopReason::None) return;  // a Disconnect stopped this poll mid-read
            if (!failure.empty() && note_poll_failure(failure)) return;
        }
    }

    // Decision 0009 rules 1 to 3: three failed polls in a row latch the fault, and a fault standing past
    // util::kLinkStalenessBound is a lost link (a box that stays plugged in and stops answering). True when lost.
    bool note_poll_failure(const std::string& reason) {
        const auto now = clock_.now();
        std::optional<std::string> latched;
        int failures = 0;
        bool stale = false;
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            latched = link_health_.note_failure(reason, kFailuresToLatch, now);
            failures = link_health_.consecutive_failures();
            stale = link_health_.fault_stale(now);
        }
        if (stale) {
            std::lock_guard<std::mutex> io(io_mutex_);
            std::string fault;
            {
                std::lock_guard<std::mutex> lock(data_mutex_);
                // Re-checked under the I/O lock: a Disconnect may have reset the health while this waited for it.
                if (!link_health_.fault_stale(now)) return false;
                fault = link_health_.fault();
            }
            try {
                lose_link_locked("SVBONY SV241 stopped answering (" + fault + ")");
            } catch (const AlpacaException&) {  // NOLINT(bugprone-empty-catch): the poll ends; the reason is kept
            }
            return true;
        }
        if (latched) {
            ALPACA_LOG_ERROR(kLog, "SV241 faulted: " + *latched);
        } else {
            ALPACA_LOG_WARN(kLog, "Poll failed (" + std::to_string(failures) + " in a row): " + reason);
        }
        return false;
    }

    // --- Served state, under data_mutex_ ---

    static bool startup(const Sv241Reading& r, Sv241Sensor s) { return r.startup[static_cast<std::size_t>(s)]; }

    // A climate sensor at its start-up placeholder: the box has started, whoever restarted it (its 12 V was cycled,
    // say). A voltage of 0 alone is not enough: it is real while the 12 V input is off.
    static bool climate_startup(const Sv241Reading& r) {
        return startup(r, Sv241Sensor::AmbientTemp) || startup(r, Sv241Sensor::Humidity) ||
               startup(r, Sv241Sensor::LensTemp);
    }

    // Every sensor but the power at its start-up placeholder at once: the box has just started.
    static bool looks_restarted(const Sv241Reading& r) {
        return startup(r, Sv241Sensor::InputVoltage) && startup(r, Sv241Sensor::AmbientTemp) &&
               startup(r, Sv241Sensor::Humidity) && startup(r, Sv241Sensor::LensTemp);
    }

    // A box that restarts mid-session sends start-up placeholders for a few seconds: each sensor keeps its last real
    // value meanwhile, for at most kSv241Warmup, then serves what it reads (a voltage that really is 0 included).
    Sv241Reading merge_startup_locked(Sv241Reading next, util::TaskClock::clock::time_point now) {
        for (int i = 0; i < kSv241Sensors; ++i) {
            const auto si = static_cast<std::size_t>(i);
            const auto sensor = static_cast<Sv241Sensor>(i);
            if (!next.startup[si]) {
                startup_since_[si].reset();
                continue;
            }
            const auto since = startup_since_[si].value_or(now);
            startup_since_[si] = since;
            if (reading_ && !reading_->startup[si] && now - since < kSv241Warmup) {
                next.value(sensor) = reading_->value(sensor);
                next.startup[si] = false;
            }
        }
        return next;
    }

    static double output_value(int id, const Sv241Outputs& o) {
        if (id < kSv241SwitchedPorts) return o.ports[static_cast<std::size_t>(id)] ? 1.0 : 0.0;
        if (id == kAdjustable) return sv241_adjustable_served_volts(o.adjustable_raw);
        return id == kPwm1 ? o.pwm1_raw : o.pwm2_raw;
    }

    // A reading outside its switch's [Min, Max] is refused, never served.
    static double checked(int id, double value) {
        const auto& i = kSwitches[static_cast<std::size_t>(id)];
        if (!std::isfinite(value) || value < i.min || value > i.max) {
            throw AlpacaException(std::string("SVBONY SV241: the ") + i.name + " reading " + number(value) +
                                      " is outside " + number(i.min) + " to " + number(i.max),
                                  AlpacaError::DriverException);
        }
        return value;
    }

    double value_locked(int id, const Sv241Reading& r) const {
        switch (id) {
            case kInputVoltage:
                return checked(id, r.input_volts);
            case kPower:
                return checked(id, r.power_watts);
            case kAmbientTemp:
                return checked(id, r.ambient_temp_c);
            case kHumidity: {
                double h = r.humidity_percent;
                if (h > 100.0 && h <= kHumidityOvershoot) h = 100.0;
                return checked(id, h);
            }
            case kDewPoint: {
                double h = r.humidity_percent;
                if (h > 100.0 && h <= kHumidityOvershoot) h = 100.0;
                const auto dew = dew_point_c(checked(kAmbientTemp, r.ambient_temp_c), checked(kHumidity, h));
                if (!dew) {
                    throw AlpacaException("SVBONY SV241: the dew point needs a humidity above 0",
                                          AlpacaError::DriverException);
                }
                return checked(id, *dew);
            }
            case kLensTemp:
                return checked(id, r.lens_temp_c);
            default:
                return output_value(id, r.outputs);
        }
    }

    void require_connected() const {
        std::lock_guard<std::mutex> lock(data_mutex_);
        require_connected_locked();
    }

    void require_connected_locked() const {
        if (connected_.load()) return;
        if (!lost_reason_.empty()) {
            throw AlpacaException("SVBONY SV241 link lost (" + lost_reason_ + "); Connect again when it is back",
                                  AlpacaError::NotConnected);
        }
        throw AlpacaException("SVBONY SV241 not connected", AlpacaError::NotConnected);
    }

    // Decision 0009 rule 1: while the fault is latched the last good values are not served, and nothing is written.
    // Returns the reading to serve. A connected driver always holds one: the Connect commits it before Connected turns
    // true, and a lost link clears both together, so the last check only guards that invariant.
    const Sv241Reading& require_serving_locked() const {
        require_connected_locked();
        if (link_health_.faulted()) {
            throw AlpacaException("SVBONY SV241 communications compromised: " + link_health_.fault(),
                                  AlpacaError::DriverException);
        }
        if (!reading_) throw AlpacaException("SVBONY SV241 has no reading yet", AlpacaError::DriverException);
        return *reading_;
    }

    int device_number_;
    Sv241ConnectionConfig config_;  // under transition_mutex_
    util::ConnectionResolver<Sv241ConnectionConfig> resolver_;
    bool resolved_ = false;  // under transition_mutex_
    util::TaskClock& clock_;

    std::atomic<bool> connected_{false};

    // The per-link I/O lock (decision 0016): every exchange, the open and the close.
    std::mutex io_mutex_;
#ifndef _WIN32
    util::SerialLink link_;
#endif

    // A leaf: the reading, the fault latch, the names; never held across an exchange.
    mutable std::mutex data_mutex_;
    std::optional<Sv241Reading> reading_;
    bool over_voltage_ = false;  // the input is above kOverVoltage and was warned about (guarded by data_mutex_)
    bool box_starting_ = false;  // the box's last reading was all start-up placeholders (guarded by data_mutex_)
    // Per Sv241Sensor: since when the box has sent its start-up placeholder (merge_startup_locked()).
    std::array<std::optional<util::TaskClock::clock::time_point>, kSv241Sensors> startup_since_;
    std::string firmware_;  // the banner of the last restart this driver saw; kept across a reconnect
    util::PolledLinkHealth link_health_;
    std::string lost_reason_;
    std::string port_;
    std::array<std::string, kSwitchCount> switch_names_;
    util::LinkLostStamp link_lost_at_;  // decision 0009 rule 3; consumed by the next Connect

    std::mutex transition_mutex_;  // set_connected() against set_connected() only (#528)
    // Last, so the slot is destroyed (and its body joined) before anything the body touches.
    util::OperationGeneration poll_generation_;
    util::AsyncOperation poll_op_;
};

}  // namespace

std::unique_ptr<SwitchDriver> create_svbony_sv241_switch(int device_number, const std::string& serial_port,
                                                         util::TaskClock& clock) {
    if (serial_port.empty()) {
        throw AlpacaException("SVBONY SV241: a serial port is required", AlpacaError::InvalidValue);
    }
    return std::make_unique<Sv241SwitchDriver>(device_number, Sv241ConnectionConfig{serial_port},
                                               util::ConnectionResolver<Sv241ConnectionConfig>{}, clock);
}

std::unique_ptr<SwitchDriver> create_svbony_sv241_switch_deferred(
    int device_number, util::ConnectionResolver<Sv241ConnectionConfig> resolver, util::TaskClock& clock) {
    if (!resolver) {
        throw AlpacaException("SVBONY SV241: a connection resolver is required", AlpacaError::InvalidValue);
    }
    return std::make_unique<Sv241SwitchDriver>(device_number, Sv241ConnectionConfig{}, std::move(resolver), clock);
}

std::unique_ptr<SwitchDriver> create_svbony_sv241_switch_by_index(int device_number, int index,
                                                                  util::TaskClock& clock) {
    // The resolver runs inside the Connect, so its scan sleeps on the driver's clock (decision 0005 rule 1).
    return create_svbony_sv241_switch_deferred(
        device_number, [index, &clock] { return resolve_sv241_by_index(index, {}, clock); }, clock);
}

std::optional<util::TaskClock::clock::time_point> consume_sv241_link_lost_at_for_testing(SwitchDriver& driver) {
    return dynamic_cast<Sv241SwitchDriver&>(driver).consume_link_lost_at_for_testing();
}

void set_sv241_poll_spawn_for_testing(SwitchDriver& driver, std::function<std::thread(std::function<void()>)> spawn) {
    dynamic_cast<Sv241SwitchDriver&>(driver).set_poll_spawn_for_testing(std::move(spawn));
}

}  // namespace alpacacore::vendor::svbony
