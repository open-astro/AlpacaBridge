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
#include <alpacacore/util/action_name.h>
#include <alpacacore/util/async_operation.h>
#include <alpacacore/util/auto_detect.h>
#include <alpacacore/util/device_name.h>
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/serial_by_id_scan.h>
#include <alpacacore/util/serial_io.h>
#include <alpacacore/vendor/primalucelab/primalucelab_ecco_driver.h>
#include <alpacacore/vendor/primalucelab/primalucelab_ecco_protocol_wrapper.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#ifndef _WIN32
#include <alpacacore/util/serial_link.h>
#include <alpacacore/util/serial_port_registry.h>
#endif

namespace alpacacore::vendor::primalucelab {

namespace {

constexpr const char* kLog = "PrimaLuceLab ECCO";
constexpr const char* kBrand = "PrimaLuceLab";
constexpr const char* kFamily = "ECCO";

constexpr int kHandshakeAttempts = 3;

// The vendor driver caches a reading for 500 ms; a poll every 2 s keeps the readings fresh without crowding the
// module, the cadence of the other polled serial drivers (the Celestron dew heater).
constexpr std::chrono::seconds kPollInterval{2};
// Decision 0009 rule 1: three failed polls in a row latch the fault.
constexpr int kFailuresToLatch = 3;

constexpr const char* kProbesAction = "eccoprobes";

std::string trim(std::string_view s) {
    std::size_t a = 0;
    std::size_t b = s.size();
    while (a < b && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
    while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
    return std::string(s.substr(a, b - a));
}

// The most digits a numeric field carries, sign not counted. The widest real field is Pa (station pressure in
// hundredths of a hPa: 97226 is 972.26 hPa), and St is a bit field under 0x200. A longer field is line noise: it gives
// no value, instead of a huge reading or an St that wraps in the cast to int.
constexpr std::size_t kMaxFieldDigits = 6;

// A value in hundredths ("2212" is 22.12); "N.A.", "--", "---", anything not an integer and anything over
// kMaxFieldDigits digits are no reading.
std::optional<double> hundredths(const std::string& text) {
    if (text.empty() || text == "N.A." || text == "--" || text == "---") return std::nullopt;
    std::size_t i = (text[0] == '-' || text[0] == '+') ? 1 : 0;
    if (i == text.size() || text.size() - i > kMaxFieldDigits) return std::nullopt;
    for (std::size_t k = i; k < text.size(); ++k) {
        if (!std::isdigit(static_cast<unsigned char>(text[k]))) return std::nullopt;
    }
    return static_cast<double>(std::strtol(text.c_str(), nullptr, 10)) / 100.0;
}

std::optional<int> integer(const std::string& text) {
    if (text.empty() || text.size() > kMaxFieldDigits) return std::nullopt;
    for (const char c : text) {
        if (!std::isdigit(static_cast<unsigned char>(c))) return std::nullopt;
    }
    return static_cast<int>(std::strtol(text.c_str(), nullptr, 10));
}

// The values a real reading can have (#3323). Not the module's ratings: the ECCO2 manual (v1.2) gives only
// "-20 to +60 degC" for exposure and no sensor ranges, so these limits keep any real reading and drop only line
// noise that fits in kMaxFieldDigits. Pa is station pressure: 300 hPa is above the highest observatory. Ha goes to
// 105 %: a capacitive humidity sensor reads a little over 100 % near saturation, just when dew matters, and that
// reading is served as kHumidityMax.
struct ReadingRange {
    double min;
    double max;
};
constexpr ReadingRange kTemperatureRangeC{-50.0, 85.0};   // Ta and the probes
constexpr ReadingRange kHumidityRange{0.0, 105.0};        // Ha, %
constexpr ReadingRange kPressureRangeHpa{300.0, 1100.0};  // Pa
constexpr double kHumidityMax = 100.0;                    // ASCOM Humidity is 0 to 100

// A value outside @p range is no reading, the same as N.A.
std::optional<double> in_range(std::optional<double> value, const ReadingRange& range) {
    if (value && (*value < range.min || *value > range.max)) return std::nullopt;
    return value;
}

// The St bits of one probe port (the vendor driver's SharedResources): "missing", then "uncalibrated".
struct ProbeBits {
    int port;
    int missing;
    int uncalibrated;
};
constexpr ProbeBits kProbeBits[3] = {{5, 0x020, 0x100}, {6, 0x010, 0x080}, {7, 0x008, 0x040}};

EccoProbeState probe_state(std::optional<int> status, const ProbeBits& bits) {
    if (!status) return EccoProbeState::Missing;  // no status: no probe reading is trusted
    if ((*status & bits.missing) != 0) return EccoProbeState::Missing;
    if ((*status & bits.uncalibrated) != 0) return EccoProbeState::Uncalibrated;
    return EccoProbeState::Ok;
}

const char* state_word(EccoProbeState state) {
    switch (state) {
        case EccoProbeState::Ok:
            return "ok";
        case EccoProbeState::Uncalibrated:
            return "uncalibrated";
        case EccoProbeState::Missing:
            break;
    }
    return "missing";
}

std::string number_text(double v) {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.2f", v);
    return buf;
}

std::string normalize_property_name(std::string name) {
    name.erase(std::remove_if(name.begin(), name.end(), [](unsigned char ch) { return !std::isalnum(ch); }),
               name.end());
    for (char& ch : name) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    return name;
}

bool is_ascom_sensor_name(const std::string& normalized) {
    static const std::set<std::string> kNames = {
        "cloudcover",     "dewpoint", "humidity",    "pressure",      "rainrate", "skybrightness", "skyquality",
        "skytemperature", "starfwhm", "temperature", "winddirection", "windgust", "windspeed"};
    return kNames.count(normalized) != 0;
}

const char* sensor_description(const std::string& normalized) {
    if (normalized == "temperature") return "Ambient temperature from the ECCO's sensor (Ta)";
    if (normalized == "humidity") return "Relative humidity from the ECCO's sensor (Ha)";
    if (normalized == "pressure") return "Station pressure from the ECCO's sensor (Pa), not reduced to sea level";
    if (normalized == "dewpoint") return "Dew point computed from the ECCO's temperature and humidity (Magnus)";
    return nullptr;
}

bool raw_port_looks_like_candidate(const std::string& port_path, const std::filesystem::path& tty_class) {
    auto descriptor = util::read_raw_tty_usb_descriptor(port_path, tty_class);
    return descriptor && util::usb_tty_descriptor_matches(*descriptor, ecco_usb_tokens());
}

}  // namespace

std::optional<EccoReading> parse_ecco_reply(std::string_view line) {
    std::string text = trim(line);
    if (!text.empty() && text.back() == '!') text.pop_back();
    if (text.rfind("#ECCO", 0) != 0) return std::nullopt;
    EccoReading reading;
    std::vector<std::pair<std::string, std::string>> fields;
    std::size_t start = 0;
    bool first = true;
    while (start <= text.size()) {
        const std::size_t end = std::min(text.find(';', start), text.size());
        const std::string field = trim(std::string_view(text).substr(start, end - start));
        start = end + 1;
        if (first) {
            reading.model = field.substr(1);  // "#ECCO2" -> "ECCO2"
            first = false;
            continue;
        }
        if (field.empty()) continue;
        const std::size_t space = field.find(' ');
        if (space == std::string::npos) {
            fields.emplace_back(field, "");
        } else {
            fields.emplace_back(field.substr(0, space), trim(std::string_view(field).substr(space + 1)));
        }
    }
    auto value_of = [&fields](std::string_view key) -> std::string {
        for (const auto& [k, v] : fields) {
            if (k == key) return v;
        }
        return {};
    };
    reading.firmware = value_of("FW");
    reading.serial = value_of("Sn");
    reading.temperature_c = in_range(hundredths(value_of("Ta")), kTemperatureRangeC);
    reading.humidity = in_range(hundredths(value_of("Ha")), kHumidityRange);
    if (reading.humidity) reading.humidity = std::min(*reading.humidity, kHumidityMax);  // a saturation overshoot
    reading.pressure_hpa = in_range(hundredths(value_of("Pa")), kPressureRangeHpa);
    reading.status = integer(value_of("St"));
    // Firmware 2.0 sends T1..T3 with T1 on port 7 and T3 on port 5 (rig, 2026-12-07; the vendor driver reads them
    // the other way round). Firmware 1.0 sends T5..T7, which the vendor driver reads as ports 5..7. The keys the packet
    // carries pick the mapping, not the FW string, so a later 2.x that still sends T1..T3 reads its probes.
    // TODO(primalucelab): confirm the firmware 1.0 mapping on a unit that runs it.
    auto has_key = [&fields](std::string_view key) {
        return std::any_of(fields.begin(), fields.end(), [key](const auto& field) { return field.first == key; });
    };
    const bool v2 = has_key("T1") || has_key("T2") || has_key("T3");
    const char* keys_v2[3] = {"T3", "T2", "T1"};
    const char* keys_v1[3] = {"T5", "T6", "T7"};
    for (int i = 0; i < 3; ++i) {
        EccoProbe& probe = reading.probes[static_cast<std::size_t>(i)];
        probe.port = kProbeBits[i].port;
        probe.state = probe_state(reading.status, kProbeBits[i]);
        probe.temperature_c = in_range(hundredths(value_of(v2 ? keys_v2[i] : keys_v1[i])), kTemperatureRangeC);
    }
    return reading;
}

std::optional<double> ecco_dew_point_c(double temperature_c, double humidity) {
    if (!std::isfinite(temperature_c) || !std::isfinite(humidity) || humidity <= 0.0) return std::nullopt;
    // Magnus formula, Sonntag 1990 constants (the WMO's).
    constexpr double a = 17.62;
    constexpr double b = 243.12;
    const double gamma = std::log(std::min(humidity, 100.0) / 100.0) + a * temperature_c / (b + temperature_c);
    return b * gamma / (a - gamma);
}

const std::vector<std::string>& ecco_usb_tokens() {
    // The ECCO2's bridge is an FTDI FT-X (0403:6015, "USB Serial Port" on Windows, the rig). FTDI bridges are
    // common, so the #GW! probe decides. TODO(primalucelab): read the descriptor strings on Linux on the rig.
    static const std::vector<std::string> tokens{"0403", "6015", "FTDI", "FT230X", "PrimaLuce", "ECCO"};
    return tokens;
}

bool probe_ecco_port(const std::string& port_path, std::string& model) {
#ifndef _WIN32
    std::string error;
    util::SerialLink link = open_ecco_link(port_path, util::SerialClaimKind::Probe, &error);
    if (!link) {
        ALPACA_LOG_DEBUG(kLog, "Probe skipped " + port_path + ": " + error);
        return false;
    }
    for (int attempt = 0; attempt < 2; ++attempt) {
        const auto exchange = ecco_read_all(link, port_path);
        if (exchange.dead) return false;
        if (!exchange.reply) continue;
        const auto reading = parse_ecco_reply(*exchange.reply);
        if (!reading) return false;  // something answered, and it is not an ECCO
        model = reading->model;
        return true;
    }
    return false;
#else
    (void)port_path;
    (void)model;
    return false;
#endif
}

std::vector<EccoPortInfo> enumerate_ecco_ports(const catalog::AttachedDeviceRoots& roots) {
    std::vector<EccoPortInfo> results;
    std::set<std::string> seen;
    struct Candidate {
        std::string path;
        std::string name;
        bool sibling = false;  // a connected ECCO holds it: count it, never open it
    };
    std::vector<Candidate> candidates;
    auto add_candidate = [&candidates](const std::string& path, const std::string& name) {
        switch (util::serial_candidate_use(path, kEccoSerialOwner)) {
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
    const auto& tokens = ecco_usb_tokens();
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

    // Probe concurrently (issue #218): a port that is not an ECCO costs the whole reply wait.
    std::vector<std::string> models(candidates.size());
    std::vector<char> found(candidates.size(), 0);
    std::vector<std::thread> workers;
    workers.reserve(candidates.size());
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        if (candidates[i].sibling) continue;
        ALPACA_LOG_INFO(kLog, "Probing " + candidates[i].path + " for a PrimaLuceLab ECCO...");
        workers.emplace_back([&, i] { found[i] = probe_ecco_port(candidates[i].path, models[i]) ? 1 : 0; });
    }
    for (auto& w : workers) w.join();

    for (std::size_t i = 0; i < candidates.size(); ++i) {
        const auto& c = candidates[i];
        if (c.sibling) {
            ALPACA_LOG_INFO(kLog, "Counted " + c.path + " without probing: a connected ECCO holds it");
            results.push_back({c.path, c.name, ""});
            continue;
        }
        if (!found[i]) continue;
        ALPACA_LOG_INFO(kLog, "Found " + models[i] + " on " + c.path);
        results.push_back({c.path, c.name, models[i]});
    }
    return results;
}

EccoConnectionConfig resolve_ecco_by_index(int index, const catalog::AttachedDeviceRoots& roots) {
    const auto ports = enumerate_ecco_ports(roots);
    if (ports.empty()) {
        throw AlpacaException(util::serial_auto_detect_failed_message("PrimaLuceLab ECCO"), AlpacaError::NotConnected);
    }
    if (index < 0 || index >= static_cast<int>(ports.size())) {
        throw AlpacaException("PrimaLuceLab ECCO index " + std::to_string(index) + " out of range (detected " +
                                  std::to_string(ports.size()) + ")",
                              AlpacaError::InvalidValue);
    }
    EccoConnectionConfig config;
    config.serial_port = ports[static_cast<std::size_t>(index)].port_path;
    ALPACA_LOG_INFO(kLog, "Auto-detected a PrimaLuceLab ECCO at " + config.serial_port);
    return config;
}

namespace {

// One reading and the Connect it was read under (link_generation_).
struct LinkRead {
    EccoReading reading;
    std::uint64_t link_generation = 0;
};

/**
 * The ECCO2 ObservingConditions driver. Locks, in order: transition_mutex_ (whole Connect/Disconnect) -> io_mutex_
 * (the wire; the per-link I/O lock of decision 0016) -> data_mutex_ (the reading, the fault latch; a leaf). A getter
 * takes data_mutex_ only and never waits on the wire.
 */
class EccoDriver final : public ObservingConditionsDriver, protected alpacacore::AsyncConnectable {
public:
    ALPACA_EXPOSE_CONNECT_ERROR()

    EccoDriver(int device_number, EccoConnectionConfig config, util::ConnectionResolver<EccoConnectionConfig> resolver,
               util::TaskClock& clock)
        : AsyncConnectable(kLog),
          device_number_(device_number),
          config_(std::move(config)),
          resolver_(std::move(resolver)),
          clock_(clock),
          poll_op_("ECCO poll", poll_generation_, clock) {}

    ~EccoDriver() override {
        shutdown_connection();  // first: joins the in-flight connect task (base contract)
        stop_polling();
        std::lock_guard<std::mutex> io(io_mutex_);
        close_link_locked();
    }

    int get_device_number() const override { return device_number_; }

    std::string get_name() const override {
        std::lock_guard<std::mutex> lock(data_mutex_);
        return model_.empty() ? std::string(kBrand) + " " + kFamily : util::branded_name(kBrand, model_);
    }

    DeviceType get_device_type() const override { return DeviceType::ObservingConditions; }

    std::string fallback_unique_id() const override { return "PRIMALUCELAB_ECCO_" + std::to_string(device_number_); }

    std::string get_description() const override {
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (port_.empty()) return "PrimaLuceLab ECCO environmental sensor (USB serial, 9600 baud)";
        std::string text = "PrimaLuceLab ECCO environmental sensor on " + port_;
        if (!serial_.empty()) text += ", serial " + serial_;
        return text;
    }

    std::string get_driver_info() const override { return "AlpacaCore PrimaLuceLab ECCO ObservingConditions Driver"; }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    int get_interface_version() const override { return 2; }

    std::optional<std::string> get_device_firmware() const override {
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (firmware_.empty()) return std::nullopt;
        return firmware_;
    }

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

    // The module's readings are instantaneous, so the only valid AveragePeriod is 0.
    double get_average_period() const override { return 0.0; }

    void set_average_period(double period) override {
        if (period != 0.0) {
            throw AlpacaException("AveragePeriod must be 0: the ECCO's readings are instantaneous",
                                  AlpacaError::InvalidValue);
        }
    }

    double get_cloud_cover() const override { return not_implemented("CloudCover"); }
    double get_rain_rate() const override { return not_implemented("RainRate"); }
    double get_sky_brightness() const override { return not_implemented("SkyBrightness"); }
    double get_sky_quality() const override { return not_implemented("SkyQuality"); }
    double get_sky_temperature() const override { return not_implemented("SkyTemperature"); }
    double get_star_fwhm() const override { return not_implemented("StarFWHM"); }
    double get_wind_direction() const override { return not_implemented("WindDirection"); }
    double get_wind_gust() const override { return not_implemented("WindGust"); }
    double get_wind_speed() const override { return not_implemented("WindSpeed"); }

    double get_temperature() const override { return served(&EccoReading::temperature_c, "temperature"); }
    double get_humidity() const override { return served(&EccoReading::humidity, "humidity"); }
    double get_pressure() const override { return served(&EccoReading::pressure_hpa, "pressure"); }

    double get_dew_point() const override {
        std::lock_guard<std::mutex> lock(data_mutex_);
        require_serving_locked();
        if (reading_.temperature_c && reading_.humidity) {
            if (const auto dew = ecco_dew_point_c(*reading_.temperature_c, *reading_.humidity)) return *dew;
        }
        throw AlpacaException("The ECCO has not reported the temperature and humidity the dew point needs",
                              AlpacaError::DriverException);
    }

    double get_time_since_last_update(std::string_view property_name) const override {
        const std::string key = normalize_property_name(std::string(property_name));
        if (!key.empty() && !is_ascom_sensor_name(key)) {
            throw AlpacaException("Unknown sensor property", AlpacaError::InvalidValue);
        }
        std::lock_guard<std::mutex> lock(data_mutex_);
        require_connected_locked();
        if (!key.empty() && !sensor_description(key)) {
            throw AlpacaException("Sensor not implemented", AlpacaError::PropertyNotImplemented);
        }
        require_not_faulted_locked();
        if (!last_update_) return -1.0;
        return std::chrono::duration<double>(clock_.now() - *last_update_).count();
    }

    std::string get_sensor_description(std::string_view property_name) const override {
        const std::string key = normalize_property_name(std::string(property_name));
        if (!is_ascom_sensor_name(key)) {
            throw AlpacaException("Unknown sensor property", AlpacaError::InvalidValue);
        }
        std::lock_guard<std::mutex> lock(data_mutex_);
        require_connected_locked();
        const char* description = sensor_description(key);
        if (!description) throw AlpacaException("Sensor not implemented", AlpacaError::PropertyNotImplemented);
        return description;
    }

    // A reading now, on the caller's thread. A failed Refresh reaches the caller and does not count towards the
    // latch (only the poll's reads do); a good one clears a standing fault, as a good poll does. Within
    // kEccoMinReadSpacing of the last #GW! the last reading is kept and nothing is sent: the module would answer Ta
    // low. read_now() refuses a driver that is not connected, under the I/O lock. A reading taken before a reconnect
    // is dropped: the Connect's own reading is newer.
    void refresh() override {
        const auto read = read_now();
        if (!read) return;
        if (after_refresh_read_for_testing_) after_refresh_read_for_testing_();
        bool restored = false;
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            require_connected_locked();  // lost or disconnected during the read: serve nothing
            if (read->link_generation != link_generation_) return;  // a reconnect read newer values meanwhile
            commit_locked(read->reading);
            restored = link_health_.on_reply();
        }
        if (restored) ALPACA_LOG_INFO(kLog, "ECCO restored: Refresh answered");
    }

    std::vector<std::string> get_supported_actions() const override { return {kProbesAction}; }

    bool can_action(std::string_view action_name) const override {
        return util::same_action_name(action_name, kProbesAction);
    }

    // {"probes":[{"port":5,"state":"ok","temperature":22.77},...]}: the three probe ports from the last reading.
    // A probe that is not ok has a null temperature: an unplugged probe still sends a number (rig, 2026-12-07).
    std::string action(std::string_view action_name, std::string_view action_parameters) override {
        (void)action_parameters;
        if (!can_action(action_name)) {
            throw AlpacaException("Action not supported: " + std::string(action_name),
                                  AlpacaError::ActionNotImplemented);
        }
        std::lock_guard<std::mutex> lock(data_mutex_);
        require_serving_locked();
        std::string out = "{\"probes\":[";
        for (std::size_t i = 0; i < reading_.probes.size(); ++i) {
            const EccoProbe& p = reading_.probes[i];
            if (i != 0) out += ",";
            out +=
                "{\"port\":" + std::to_string(p.port) + ",\"state\":\"" + state_word(p.state) + "\",\"temperature\":";
            out += (p.state == EccoProbeState::Ok && p.temperature_c) ? number_text(*p.temperature_c) : "null";
            out += "}";
        }
        return out + "]}";
    }

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return link_lost_at_.consume();
    }

    void set_poll_spawn_for_testing(std::function<std::thread(std::function<void()>)> spawn) {
        poll_op_.set_spawn_for_testing(std::move(spawn));
    }

    void set_after_refresh_read_for_testing(std::function<void()> hook) {
        after_refresh_read_for_testing_ = std::move(hook);
    }

private:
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
        EccoReading first;
        util::connect_resolved(
            config_, resolved_, resolver_,
            [this, &first](const EccoConnectionConfig& cfg) {
                try {
                    first = open_and_identify(cfg.serial_port);
                } catch (const AlpacaException& e) {
                    // Only a vanished node, or a port another kind of device now holds (#1202), is stale; a module
                    // that missed a reply on a present port is not, and must not start a scan.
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
            model_ = first.model;
            firmware_ = first.firmware;
            serial_ = first.serial;
            ++link_generation_;
            commit_locked(first);
            last_send_ = last_update_;  // the handshake's #GW!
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
        ALPACA_LOG_INFO(
            kLog, "Connected to " + first.model + " on " + config_.serial_port + " (firmware " + first.firmware + ")");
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
        reading_ = EccoReading{};
        last_update_.reset();
        last_send_.reset();
        link_health_.reset();  // rule 5: the kept fault text ends at the Disconnect
        lost_reason_.clear();
        port_.clear();
        model_.clear();
        firmware_.clear();
        serial_.clear();
    }

    // Opens the port and reads one packet. Any throw leaves the port closed.
    EccoReading open_and_identify(const std::string& port) {
        std::lock_guard<std::mutex> io(io_mutex_);
#ifndef _WIN32
        std::string error;
        link_ = open_ecco_link(port, util::SerialClaimKind::Link, &error);
        if (!link_) throw AlpacaException(error, AlpacaError::NotConnected);
        link_port_ = port;
        std::string last_reply;
        for (int attempt = 0; attempt < kHandshakeAttempts; ++attempt) {
            // An auto-detect probe, or the link a Disconnect closed, may have read this port moments ago, and a
            // retry follows its unanswered try after only the 1 s reply timeout: the module may have taken that try
            // and lost the reply. A read now would answer Ta low (kEccoMinReadSpacing). Wire time, in the wrapper
            // (decision 0005 rule 6).
            ecco_wait_read_spacing(port);
            const auto exchange = ecco_read_all(link_, port);
            if (exchange.dead) {
                close_link_locked();
                throw AlpacaException("The ECCO's port " + port + " went away during the connect (errno " +
                                          std::to_string(exchange.err) + ")",
                                      AlpacaError::NotConnected);
            }
            if (!exchange.reply) {
                // INFO, not WARN: a Connect that fails is logged once, at ERROR, by AsyncConnectable.
                ALPACA_LOG_INFO(kLog, "No reply to #GW! on " + port + " (attempt " + std::to_string(attempt + 1) +
                                          " of " + std::to_string(kHandshakeAttempts) + ")");
                continue;
            }
            if (auto reading = parse_ecco_reply(*exchange.reply)) {
                link_.clear_loss();  // a hangup the retries absorbed is not a loss
                return std::move(*reading);
            }
            last_reply = *exchange.reply;
        }
        close_link_locked();
        if (!last_reply.empty()) {
            throw AlpacaException("The device on " + port + " is not a PrimaLuceLab ECCO (it answered \"" +
                                      last_reply.substr(0, 60) + "\" to #GW!). Check the port in the device settings.",
                                  AlpacaError::NotConnected);
        }
        throw AlpacaException("No PrimaLuceLab ECCO answered on " + port +
                                  ". Check the ECCO's USB cable, and that no other program has its port open.",
                              AlpacaError::NotConnected);
#else
        (void)port;
        throw AlpacaException("The PrimaLuceLab ECCO driver is Linux-only", AlpacaError::DriverException);
#endif
    }

    void close_link_locked() {
#ifndef _WIN32
        link_.close();  // releases TIOCEXCL and the registry claim; a no-op once closed
        link_.clear_loss();
#endif
    }

    // --- The wire ---

    // One #GW! under the I/O lock. A hangup or a loss errno is a lost link at once (decision 0009 rule 2): the port
    // is released, Connected turns false, and NotConnected is thrown. Silence or a bad packet is DriverException.
    // nullopt, with nothing sent, while the last #GW! on this link, answered or not, is younger than
    // kEccoMinReadSpacing on the task clock: checked under the I/O lock, so a Refresh and a poll that race each other
    // send one #GW!, not two back to back, and a Refresh right after a failed poll sends nothing either.
    std::optional<LinkRead> read_now() {
        require_connected();  // at once, not after a Connect's handshake holding the I/O lock
        std::lock_guard<std::mutex> io(io_mutex_);
#ifndef _WIN32
        std::uint64_t generation = 0;
        {
            // Again under the I/O lock, where Connected implies an open link: a loss closes it and clears Connected
            // under this lock, and a Disconnect clears Connected before it closes.
            std::lock_guard<std::mutex> lock(data_mutex_);
            require_connected_locked();
            if (read_spaced_locked()) return std::nullopt;
            last_send_ = clock_.now();
            generation = link_generation_;
        }
        const auto exchange = ecco_read_all(link_, link_port_);
        if (exchange.dead) {
            lose_link_locked("PrimaLuceLab ECCO serial link lost (errno " + std::to_string(exchange.err) + ")");
        }
        if (!exchange.reply) {
            throw AlpacaException("The PrimaLuceLab ECCO did not answer #GW!", AlpacaError::DriverException);
        }
        auto reading = parse_ecco_reply(*exchange.reply);
        if (!reading) {
            throw AlpacaException("Unexpected reply from the PrimaLuceLab ECCO: " + exchange.reply->substr(0, 60),
                                  AlpacaError::DriverException);
        }
        return LinkRead{std::move(*reading), generation};
#else
        throw AlpacaException("PrimaLuceLab ECCO not connected", AlpacaError::NotConnected);
#endif
    }

    // Caller holds io_mutex_. Decision 0009 rule 3: Connected false, the port released, the reason kept for
    // get_link_fault() (rule 5) and the loss stamped once on the task clock. Only a loss while connected is kept: a
    // Disconnect that cleared the state first, or an earlier loss, already ended this connection (rule 5).
    [[noreturn]] void lose_link_locked(const std::string& reason) {
        close_link_locked();
        bool was_connected = false;
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            was_connected = connected_.exchange(false);
            if (was_connected) lost_reason_ = reason;
            reading_ = EccoReading{};
            last_update_.reset();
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
            std::optional<LinkRead> read;
            std::string failure;
            try {
                read = read_now();
            } catch (const AlpacaException& e) {
                if (e.error_code() == AlpacaError::NotConnected) return;  // lost: only a Connect starts another poll
                failure = e.what();
            }
            if (ctx.stop_reason() != util::StopReason::None) return;  // a Disconnect stopped this poll mid-read
            if (read) {
                note_poll_reply(*read);
            } else if (failure.empty()) {
                continue;  // a Refresh read moments ago (kEccoMinReadSpacing): nothing sent
            } else if (note_poll_failure(failure)) {
                return;
            }
        }
    }

    void note_poll_reply(const LinkRead& read) {
        bool restored = false;
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            if (!connected_.load()) return;
            // As refresh() does: a reading from an earlier Connect is never served. Connect and Disconnect join the
            // poll today, so this holds only if a later change lets a poll outlive a reconnect.
            if (read.link_generation != link_generation_) return;
            commit_locked(read.reading);
            restored = link_health_.on_reply();
        }
        if (restored) ALPACA_LOG_INFO(kLog, "ECCO restored: the poll answered again");
    }

    // Decision 0009 rules 1 to 3: three failed polls in a row latch the fault, and a fault standing past
    // util::kLinkStalenessBound is a lost link (a module that stays plugged in and stops answering). True when lost.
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
                if (!link_health_.fault_stale(now)) return false;  // a Refresh answered meanwhile and cleared it
                fault = link_health_.fault();
            }
            try {
                lose_link_locked("PrimaLuceLab ECCO stopped answering (" + fault + ")");
            } catch (const AlpacaException&) {  // NOLINT(bugprone-empty-catch): the poll ends; the reason is kept
            }
            return true;
        }
        if (latched) {
            ALPACA_LOG_ERROR(kLog, "ECCO faulted: " + *latched);
        } else {
            ALPACA_LOG_WARN(kLog, "Poll failed (" + std::to_string(failures) + " in a row): " + reason);
        }
        return false;
    }

    // --- Served state, under data_mutex_ ---

    // The last #GW! on this link, answered or not, is younger than kEccoMinReadSpacing on the task clock.
    bool read_spaced_locked() const { return last_send_ && clock_.now() - *last_send_ < kEccoMinReadSpacing; }

    void commit_locked(const EccoReading& reading) {
        reading_ = reading;
        last_update_ = clock_.now();
    }

    double not_implemented(const char* property) const {
        require_connected();
        throw AlpacaException(std::string(property) + " not implemented: the ECCO has no such sensor",
                              AlpacaError::PropertyNotImplemented);
    }

    double served(std::optional<double> EccoReading::*member, const char* property) const {
        std::lock_guard<std::mutex> lock(data_mutex_);
        require_serving_locked();
        const std::optional<double>& value = reading_.*member;
        if (!value) {
            throw AlpacaException(std::string("The ECCO has not reported its ") + property,
                                  AlpacaError::DriverException);
        }
        return *value;
    }

    void require_connected() const {
        std::lock_guard<std::mutex> lock(data_mutex_);
        require_connected_locked();
    }

    void require_connected_locked() const {
        if (connected_.load()) return;
        if (!lost_reason_.empty()) {
            throw AlpacaException("PrimaLuceLab ECCO link lost (" + lost_reason_ + "); Connect again when it is back",
                                  AlpacaError::NotConnected);
        }
        throw AlpacaException("PrimaLuceLab ECCO not connected", AlpacaError::NotConnected);
    }

    // Decision 0009 rule 1: while the fault is latched the last good values are not served.
    void require_not_faulted_locked() const {
        if (link_health_.faulted()) {
            throw AlpacaException("PrimaLuceLab ECCO communications compromised: " + link_health_.fault(),
                                  AlpacaError::DriverException);
        }
    }

    void require_serving_locked() const {
        require_connected_locked();
        require_not_faulted_locked();
    }

    int device_number_;
    EccoConnectionConfig config_;  // under transition_mutex_
    util::ConnectionResolver<EccoConnectionConfig> resolver_;
    bool resolved_ = false;  // under transition_mutex_
    util::TaskClock& clock_;

    std::atomic<bool> connected_{false};

    // The per-link I/O lock (decision 0016): every exchange, the open and the close.
    std::mutex io_mutex_;
#ifndef _WIN32
    util::SerialLink link_;
#endif
    std::string link_port_;  // the port link_ was opened on, for the read spacing; under io_mutex_
    std::function<void()> after_refresh_read_for_testing_;  // set only while no Refresh is in flight

    // A leaf: the reading, its time, the fault latch and the identity; never held across an exchange.
    mutable std::mutex data_mutex_;
    EccoReading reading_;
    std::optional<util::TaskClock::clock::time_point> last_update_;
    std::optional<util::TaskClock::clock::time_point> last_send_;  // the last #GW! on this link (the read spacing)
    std::uint64_t link_generation_ = 0;                            // one more at each Connect's reading
    util::PolledLinkHealth link_health_;
    std::string lost_reason_;
    std::string port_;
    std::string model_;
    std::string firmware_;
    std::string serial_;
    util::LinkLostStamp link_lost_at_;  // decision 0009 rule 3; consumed by the next Connect

    std::mutex transition_mutex_;  // set_connected() against set_connected() only (#528)
    // Last, so the slot is destroyed (and its body joined) before anything the body touches.
    util::OperationGeneration poll_generation_;
    util::AsyncOperation poll_op_;
};

}  // namespace

std::unique_ptr<ObservingConditionsDriver> create_primalucelab_ecco(int device_number, const std::string& serial_port,
                                                                    util::TaskClock& clock) {
    if (serial_port.empty()) {
        throw AlpacaException("PrimaLuceLab ECCO: a serial port is required", AlpacaError::InvalidValue);
    }
    return std::make_unique<EccoDriver>(device_number, EccoConnectionConfig{serial_port},
                                        util::ConnectionResolver<EccoConnectionConfig>{}, clock);
}

std::unique_ptr<ObservingConditionsDriver> create_primalucelab_ecco_deferred(
    int device_number, util::ConnectionResolver<EccoConnectionConfig> resolver, util::TaskClock& clock) {
    if (!resolver) {
        throw AlpacaException("PrimaLuceLab ECCO: a connection resolver is required", AlpacaError::InvalidValue);
    }
    return std::make_unique<EccoDriver>(device_number, EccoConnectionConfig{}, std::move(resolver), clock);
}

std::unique_ptr<ObservingConditionsDriver> create_primalucelab_ecco_by_index(int device_number, int index,
                                                                             util::TaskClock& clock) {
    return create_primalucelab_ecco_deferred(device_number, [index] { return resolve_ecco_by_index(index); }, clock);
}

std::optional<util::TaskClock::clock::time_point> consume_ecco_link_lost_at_for_testing(
    ObservingConditionsDriver& driver) {
    return dynamic_cast<EccoDriver&>(driver).consume_link_lost_at_for_testing();
}

void set_ecco_poll_spawn_for_testing(ObservingConditionsDriver& driver,
                                     std::function<std::thread(std::function<void()>)> spawn) {
    dynamic_cast<EccoDriver&>(driver).set_poll_spawn_for_testing(std::move(spawn));
}

void set_ecco_after_refresh_read_for_testing(ObservingConditionsDriver& driver, std::function<void()> hook) {
    dynamic_cast<EccoDriver&>(driver).set_after_refresh_read_for_testing(std::move(hook));
}

}  // namespace alpacacore::vendor::primalucelab
