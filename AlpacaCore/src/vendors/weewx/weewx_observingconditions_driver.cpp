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
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/http_client.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
#include <alpacacore/util/observation_age.h>
#include <alpacacore/vendor/weewx/weewx_observingconditions_driver.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <limits>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <thread>
#include <unordered_map>
#include <unordered_set>

namespace alpacacore::vendor::weewx {

namespace {

// A unit the feed can name in a sensor's "units" member, as normalize_unit() spells it: WeeWX's own label or its unit
// name, and the usual short forms. The value in ASCOM's unit is (value + offset) * scale.
struct Unit {
    std::string_view label;
    double offset;
    double scale;
};

constexpr std::array<Unit, 6> kTemperatureUnits{{
    {"f", -32.0, 5.0 / 9.0},
    {"degree_f", -32.0, 5.0 / 9.0},
    {"c", 0.0, 1.0},
    {"degree_c", 0.0, 1.0},
    {"k", -273.15, 1.0},
    {"degree_k", -273.15, 1.0},
}};

constexpr std::array<Unit, 14> kSpeedUnits{{
    {"mph", 0.0, 0.44704},
    {"mile_per_hour", 0.0, 0.44704},
    {"km/h", 0.0, 1.0 / 3.6},
    {"kmh", 0.0, 1.0 / 3.6},
    {"kph", 0.0, 1.0 / 3.6},
    {"km_per_hour", 0.0, 1.0 / 3.6},
    {"m/s", 0.0, 1.0},
    {"mps", 0.0, 1.0},
    {"meter_per_second", 0.0, 1.0},
    {"knots", 0.0, 1852.0 / 3600.0},
    {"knot", 0.0, 1852.0 / 3600.0},
    {"kn", 0.0, 1852.0 / 3600.0},
    {"kt", 0.0, 1852.0 / 3600.0},
    {"kts", 0.0, 1852.0 / 3600.0},
}};

constexpr std::array<Unit, 5> kPressureUnits{{
    {"inhg", 0.0, 33.8638866667},
    {"mbar", 0.0, 1.0},
    {"hpa", 0.0, 1.0},
    {"kpa", 0.0, 10.0},
    {"mmhg", 0.0, 1.33322387415},
}};

// Humidity is a percentage in every WeeWX unit system, so a feed that leaves its unit out is still clear.
constexpr std::array<Unit, 3> kHumidityUnits{{{"%", 0.0, 1.0}, {"percent", 0.0, 1.0}, {"", 0.0, 1.0}}};

constexpr const char* kDriverComponent = "WeeWX";

// Decision 0009 rule 1, issue #1984: three failed poll fetches in a row latch the link fault, the count every polled
// driver in the decision 0009 Adoption table uses.
constexpr int kFailuresToLatch = 3;

struct SensorSnapshot {
    double temperature_c{std::numeric_limits<double>::quiet_NaN()};
    double humidity{std::numeric_limits<double>::quiet_NaN()};
    double dewpoint_c{std::numeric_limits<double>::quiet_NaN()};
    double wind_speed_ms{std::numeric_limits<double>::quiet_NaN()};
    double pressure_hpa{std::numeric_limits<double>::quiet_NaN()};
    double sky_quality{std::numeric_limits<double>::quiet_NaN()};
    double sky_temperature_c{std::numeric_limits<double>::quiet_NaN()};
    double observed_epoch_s{std::numeric_limits<double>::quiet_NaN()};  // NaN when the feed reports no time
    std::chrono::system_clock::time_point fetched{};
    // Why a sensor's value is refused, by normalized ASCOM name: its unit is missing or unknown (#3916).
    std::unordered_map<std::string, std::string> refused;
    std::uint64_t fetch_serial{0};  // the order the fetches started in; a later one is newer
};

// Takes its copy by value and edits it in place: a local string built here would leave its exception-only cleanup on
// the closing brace, a line gcov counts and no test can run (#2894).
std::string normalize_property_name(std::string name) {
    name.erase(std::remove_if(name.begin(), name.end(), [](unsigned char ch) { return !std::isalnum(ch); }),
               name.end());
    for (char& ch : name) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    return name;
}

// The sensor names IObservingConditions defines, normalized. A name outside
// this set is InvalidValue; one inside it that the station does not serve is
// NotImplemented.
bool is_ascom_sensor_name(const std::string& normalized) {
    static const std::unordered_set<std::string> kSensorNames = {
        "cloudcover",     "dewpoint", "humidity",    "pressure",      "rainrate", "skybrightness", "skyquality",
        "skytemperature", "starfwhm", "temperature", "winddirection", "windgust", "windspeed"};
    return kSensorNames.count(normalized) != 0;
}

constexpr std::size_t kNpos = std::string_view::npos;

std::size_t skip_space(std::string_view text, std::size_t i) {
    while (i < text.size() && std::isspace(static_cast<unsigned char>(text[i]))) {
        ++i;
    }
    return i;
}

// One past the closing quote of the JSON string whose opening quote is text[open], stepping over escapes; npos when
// the string never closes.
std::size_t string_end(std::string_view text, std::size_t open) {
    for (std::size_t i = open + 1; i < text.size(); ++i) {
        if (text[i] == '\\') {
            ++i;
        } else if (text[i] == '"') {
            return i + 1;
        }
    }
    return kNpos;
}

// The index of the bracket that closes the object or array opening at text[open]; a bracket inside a string does not
// count. npos when it never closes (a cut-off reply).
std::size_t closing_bracket(std::string_view text, std::size_t open) {
    int depth = 0;
    std::size_t i = open;
    while (i < text.size()) {
        const char ch = text[i];
        if (ch == '"') {
            i = string_end(text, i);
            continue;
        }
        if (ch == '{' || ch == '[') {
            ++depth;
        } else if ((ch == '}' || ch == ']') && --depth == 0) {
            return i;
        }
        ++i;
    }
    return kNpos;
}

// The members of the object opening at text[open] (between its braces); nullopt when text[open] is not '{' or the
// object never closes.
std::optional<std::string_view> object_body(std::string_view text, std::size_t open) {
    if (open >= text.size() || text[open] != '{') {
        return std::nullopt;
    }
    const std::size_t close = closing_bracket(text, open);
    if (close == kNpos) {
        return std::nullopt;
    }
    return text.substr(open + 1, close - open - 1);
}

// Where the value of the object's own member `key` starts, given the object's body; a member of a nested object or
// array does not count. npos when the object has no such member.
std::size_t member_value_pos(std::string_view body, std::string_view key) {
    std::size_t i = 0;
    while (i < body.size()) {
        const char ch = body[i];
        if (ch == '"') {
            const std::size_t end = string_end(body, i);
            const std::size_t colon = skip_space(body, end);
            if (colon < body.size() && body[colon] == ':' && body.substr(i + 1, end - i - 2) == key) {
                return skip_space(body, colon + 1);
            }
            i = end;
            continue;
        }
        if (ch == '{' || ch == '[') {
            i = std::min(closing_bracket(body, i), body.size());  // step over the nested value
        }
        ++i;
    }
    return kNpos;
}

// The body of the object the member `key` of the object `body` holds; nullopt when that member's own value is not an
// object (#3483: never a following field's object, nor one in a nested object).
std::optional<std::string_view> member_object(std::string_view body, std::string_view key) {
    return object_body(body, member_value_pos(body, key));
}

// The number at text[start], the start of a value as member_value_pos gives it.
std::optional<double> parse_numeric_value(std::string_view text, std::size_t start) {
    if (start >= text.size() || text.substr(start, 4) == "null") {
        return std::nullopt;
    }
    std::string temp(text.substr(start));
    char* end = nullptr;
    const double value = std::strtod(temp.c_str(), &end);
    if (end == temp.c_str()) {
        return std::nullopt;
    }
    return value;
}

// The number the member `key` of the object `body` holds: the "value" member of that member's own object or, when
// `bare_allowed`, a bare number right after its colon. Nothing past the member's own value is read, so a key holding
// null, a bare number, a string or an object with no "value" never takes a following field's number, and a key of a
// nested object is not the member (#3483).
std::optional<double> parse_current_value(std::string_view body, std::string_view key, bool bare_allowed = false) {
    const std::size_t value_pos = member_value_pos(body, key);
    if (const auto object = object_body(body, value_pos)) {
        return parse_numeric_value(*object, member_value_pos(*object, "value"));
    }
    if (!bare_allowed) {
        return std::nullopt;
    }
    return parse_numeric_value(body, value_pos);
}

// The "units" string of the sensor object `object`; empty when it has none or it is not a string.
std::string unit_label(std::string_view object) {
    const std::size_t open = member_value_pos(object, "units");
    if (open >= object.size() || object[open] != '"') {
        return {};
    }
    return std::string(object.substr(open + 1, string_end(object, open) - open - 2));
}

// A unit label without its degree sign (as UTF-8, a JSON escape or an HTML entity: WeeWX's three encodings), its
// spaces and JSON's optional escape of '/', in lower case. Edits its copy in place, as normalize_property_name().
std::string normalize_unit(std::string label) {
    for (const std::string_view noise :
         {"\xC2\xB0", "\\u00b0", "\\u00B0", "&#176;", "&deg;", " ", "\\"}) {  // the lone backslash last
        for (std::size_t at = label.find(noise); at != std::string::npos; at = label.find(noise)) {
            label.erase(at, noise.size());
        }
    }
    for (char& ch : label) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    return label;
}

// Why a value in the unit `label` (normalized) is refused. The label comes from the feed, so the text a client reads
// holds 16 of its characters at most and only printable ASCII.
std::string refusal_text(std::string_view key, std::string label) {
    label.resize(std::min<std::size_t>(label.size(), 16));
    std::replace_if(label.begin(), label.end(), [](unsigned char ch) { return ch < 0x20 || ch > 0x7E; }, '?');
    return "WeeWX " + std::string(key) +
           (label.empty() ? " has no units in the feed" : " has a unit this driver does not know: " + label);
}

// The sensor `key` of the current block in ASCOM's unit. NaN when it has no value, and when its unit is missing or
// not one of `units`: the reason then goes to `refused` under the ASCOM name `property`, so the sensor's getter raises
// it instead of serving a number in the wrong unit (#3916).
double read_sensor(std::string_view current, std::string_view key, std::span<const Unit> units, const char* property,
                   std::unordered_map<std::string, std::string>& refused) {
    const auto value = parse_current_value(current, key);
    if (!value || !std::isfinite(*value)) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    const std::string label = normalize_unit(unit_label(member_object(current, key).value_or(std::string_view{})));
    const auto unit = std::find_if(units.begin(), units.end(), [&label](const Unit& u) { return u.label == label; });
    if (unit == units.end()) {
        refused[property] = refusal_text(key, label);
        return std::numeric_limits<double>::quiet_NaN();
    }
    return (*value + unit->offset) * unit->scale;
}

// Parse a Unix-epoch timestamp field (either a bare number after the key, or a
// nested {"value": n} object like the sensor fields). Values that look like
// milliseconds are converted to seconds.
std::optional<double> parse_epoch_seconds(std::string_view block, std::string_view key) {
    const std::optional<double> value = parse_current_value(block, key, /*bare_allowed=*/true);
    if (!value.has_value() || value.value() <= 0.0) {
        return std::nullopt;
    }
    double epoch = value.value();
    if (epoch > 1e12) {
        epoch /= 1000.0;  // milliseconds → seconds
    }
    return epoch;
}

WeeWxCurrentValues to_values(const SensorSnapshot& snapshot) {
    return WeeWxCurrentValues{
        snapshot.temperature_c,
        snapshot.humidity,
        snapshot.dewpoint_c,
        snapshot.wind_speed_ms,
        snapshot.pressure_hpa,
        snapshot.sky_quality,
        snapshot.sky_temperature_c
    };
}

// `fetched` is the bridge's clock at the fetch.
SensorSnapshot parse_snapshot(std::string_view payload, std::chrono::system_clock::time_point fetched) {
    SensorSnapshot snapshot;
    // Each key is a member of its own object (#3483): lcd_datasheet of the top-level object, current of lcd_datasheet.
    const auto top_block = object_body(payload, skip_space(payload, 0));
    const auto lcd_block = top_block ? member_object(*top_block, "lcd_datasheet") : std::nullopt;
    if (!top_block || !lcd_block) {
        throw AlpacaException("WeeWX payload missing lcd_datasheet", AlpacaError::DriverException);
    }
    const auto current_block = member_object(*lcd_block, "current");
    if (!current_block) {
        throw AlpacaException("WeeWX payload missing current data", AlpacaError::DriverException);
    }

    const std::string_view current = *current_block;
    auto& refused = snapshot.refused;
    snapshot.temperature_c = read_sensor(current, "outTemp", kTemperatureUnits, "temperature", refused);
    snapshot.humidity = read_sensor(current, "outHumidity", kHumidityUnits, "humidity", refused);
    snapshot.dewpoint_c = read_sensor(current, "dewpoint", kTemperatureUnits, "dewpoint", refused);
    snapshot.wind_speed_ms = read_sensor(current, "wind_speed", kSpeedUnits, "windspeed", refused);
    // WeeWX's `pressure` is the pressure at the station, which ASCOM asks for; its `barometer` is reduced to sea level
    // and is never served (#3916).
    snapshot.pressure_hpa = read_sensor(current, "pressure", kPressureUnits, "pressure", refused);
    snapshot.sky_temperature_c = read_sensor(current, "sqmTemp", kTemperatureUnits, "skytemperature", refused);
    // A sky quality is in mag/arcsec2 in every unit system, and WeeWX has no unit for it: its label is not read.
    snapshot.sky_quality = parse_current_value(current, "sqm").value_or(std::numeric_limits<double>::quiet_NaN());

    // The OBSERVATION time reported by WeeWX, not the fetch time: stamping at fetch would make a dead station (serving
    // a stale payload) report TimeSinceLastUpdate ≈ 0 forever. util::ObservationAge turns it into the age.
    std::optional<double> epoch = parse_epoch_seconds(*current_block, "dateTime");
    if (!epoch.has_value()) {
        epoch = parse_epoch_seconds(*lcd_block, "dateTime");
    }
    if (!epoch.has_value()) {
        epoch = parse_epoch_seconds(*top_block, "generation_time");
    }
    snapshot.observed_epoch_s = epoch.value_or(std::numeric_limits<double>::quiet_NaN());
    snapshot.fetched = fetched;
    return snapshot;
}

class WeeWxObservingConditionsDriver final : public ObservingConditionsDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    WeeWxObservingConditionsDriver(int device_number, WeeWxHttpConfig config, std::shared_ptr<util::HttpClient> http,
                                   util::TaskClock& clock)
        : AsyncConnectable(kDriverComponent),
          device_number_(device_number),
          config_(std::move(config)),
          http_(std::move(http)),
          clock_(clock),
          connected_(false),
          poll_op_("WeeWX poll", poll_generation_, clock) {
        seams_.poll_spawn.bind(poll_op_);
        seams_.connection_spawn.bind_sink(
            [this](util::TestSpawn::Spawn spawn) { set_connection_spawn_for_testing(std::move(spawn)); });
        if (config_.url.empty()) {
            throw AlpacaException("WeeWX URL is required", AlpacaError::InvalidValue);
        }
        if (!http_) {
            throw AlpacaException("WeeWX HTTP client is required", AlpacaError::InvalidValue);
        }
    }

    ~WeeWxObservingConditionsDriver() override {
        // Blocks new connection tasks, then joins the in-flight one — MUST be
        // first, before members the task touches are destroyed (base contract).
        shutdown_connection();
        stop_polling();
    }

    int get_device_number() const override {
        return device_number_;
    }

    std::string get_name() const override {
        return "WeeWX ObservingConditions";
    }

    DeviceType get_device_type() const override {
        return DeviceType::ObservingConditions;
    }

    std::string fallback_unique_id() const override { return "WEEWX_OC_" + std::to_string(device_number_); }

    std::string get_description() const override {
        return "WeeWX ObservingConditions from HTTP JSON";
    }

    std::string get_driver_info() const override {
        return "AlpacaCore WeeWX ObservingConditions Driver";
    }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    int get_interface_version() const override { return 2; }

    bool get_connected() const override {
        return connected_.load();
    }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    // Decision 0009 rule 5: the one fault text. The latched fault while the feed is faulted, kept after a loss until
    // the next Connect or Disconnect; empty once a fetch has answered.
    std::string get_link_fault() const override {
        std::lock_guard<std::mutex> lock(data_mutex_);
        return link_health_.fault();
    }

    void set_connected(bool connected) override {
        // Serialize whole transitions against each other (issue #528): the
        // base's record/consume gates only see an ASYNC connect. With a sync
        // connect in flight on thread A, a sync disconnect on thread B saw
        // "not connected" twice (nothing in flight, idempotent) and returned
        // as a no-op while A went on to store true -- the client was told
        // the disconnect succeeded and the device ended up Connected. Held
        // only for set_connected() against set_connected(); getters stay free.
        std::lock_guard<std::mutex> transition(transition_mutex_);
        // Base gates first: a sync disconnect during an in-flight connect
        // looks idempotent (both sides see disconnected) and would be silently
        // dropped without the record; a connect must honor a newer pending
        // disconnect by staying down.
        if (!connected && record_disconnect_if_connect_in_flight(connected_.load())) {
            std::lock_guard<std::mutex> lock(data_mutex_);
            link_health_.reset();  // rule 5: a recorded Disconnect ends the kept fault text too
            return;
        }
        if (connected && consume_pending_disconnect(connected_.load())) {
            return;
        }
        if (connected) {
            if (connected_.load()) {
                return;  // idempotent: connected, and the poll is running
            }
            // Decision 0009 rule 4: only this Connect relinks a lost feed. The poll that declared the loss has
            // returned or is returning; join it so start_polling() below starts a fresh one.
            stop_polling();
            {
                std::lock_guard<std::mutex> lock(data_mutex_);
                link_health_.reset();  // rule 5: the kept fault text ends at the next Connect
            }
            (void)link_lost_at_.consume();  // the relink consumes the loss stamp (decision 0009 rule 3)
            SensorSnapshot snapshot = fetch_snapshot();
            {
                std::lock_guard<std::mutex> lock(data_mutex_);
                (void)commit_snapshot_locked(snapshot);  // nothing else commits while disconnected
            }
            connected_.store(true);
            try {
                start_polling();
            } catch (...) {
                connected_.store(false);  // no poll thread: do not report Connected
                throw;
            }
        } else {
            stop_polling();
            connected_.store(false);
            std::lock_guard<std::mutex> lock(data_mutex_);
            link_health_.reset();  // rule 5: the kept fault text ends at the next Disconnect
        }
    }

    // WeeWX serves instantaneous readings, so the only valid AveragePeriod is 0.
    double get_average_period() const override { return 0.0; }

    void set_average_period(double period) override {
        if (period != 0.0) {
            throw AlpacaException("AveragePeriod must be 0: WeeWX readings are instantaneous",
                                  AlpacaError::InvalidValue);
        }
    }

    double get_cloud_cover() const override {
        require_connected();
        throw AlpacaException("CloudCover not implemented", AlpacaError::PropertyNotImplemented);
    }

    double get_dew_point() const override {
        return get_value_or_nan(&SensorSnapshot::dewpoint_c, "dewpoint");
    }

    double get_humidity() const override {
        return get_value_or_nan(&SensorSnapshot::humidity, "humidity");
    }

    double get_pressure() const override {
        return get_value_or_nan(&SensorSnapshot::pressure_hpa, "pressure");
    }

    double get_rain_rate() const override {
        require_connected();
        throw AlpacaException("RainRate not implemented", AlpacaError::PropertyNotImplemented);
    }

    double get_sky_brightness() const override {
        require_connected();
        throw AlpacaException("SkyBrightness not implemented", AlpacaError::PropertyNotImplemented);
    }

    double get_sky_quality() const override {
        return get_value_or_nan(&SensorSnapshot::sky_quality, "skyquality");
    }

    double get_sky_temperature() const override {
        return get_value_or_nan(&SensorSnapshot::sky_temperature_c, "skytemperature");
    }

    double get_star_fwhm() const override {
        require_connected();
        throw AlpacaException("StarFWHM not implemented", AlpacaError::PropertyNotImplemented);
    }

    double get_temperature() const override {
        return get_value_or_nan(&SensorSnapshot::temperature_c, "temperature");
    }

    double get_wind_direction() const override {
        require_connected();
        throw AlpacaException("WindDirection not implemented", AlpacaError::PropertyNotImplemented);
    }

    double get_wind_gust() const override {
        require_connected();
        throw AlpacaException("WindGust not implemented", AlpacaError::PropertyNotImplemented);
    }

    double get_wind_speed() const override {
        return get_value_or_nan(&SensorSnapshot::wind_speed_ms, "windspeed");
    }

    double get_time_since_last_update(std::string_view property_name) const override {
        const std::string key = normalize_property_name(std::string(property_name));
        if (!key.empty() && !is_ascom_sensor_name(key)) {
            throw AlpacaException("Unknown sensor property", AlpacaError::InvalidValue);
        }
        // Parameter validation precedes the connection check (ASCOM contract).
        require_connected();
        // supported_properties_ is mutated by the poll thread under data_mutex_;
        // every read must hold the same lock.
        std::lock_guard<std::mutex> lock(data_mutex_);
        require_connected_locked();  // the poll may have lost the feed since the check above
        const auto now = std::chrono::system_clock::now();
        const auto task_now = clock_.now();
        std::optional<double> age;
        if (key.empty()) {
            require_not_faulted_locked();
            // An empty name asks for the most recent update of any sensor.
            for (const auto& entry : property_last_update_) {
                const double sensor_age = entry.second.age_s(now, task_now);
                age = std::min(age.value_or(sensor_age), sensor_age);
            }
        } else {
            if (!supported_properties_.count(key)) {
                throw AlpacaException("Sensor not implemented", AlpacaError::PropertyNotImplemented);
            }
            require_not_faulted_locked();
            auto it = property_last_update_.find(key);
            if (it != property_last_update_.end()) {
                age = it->second.age_s(now, task_now);
            }
        }
        return age.value_or(-1.0);
    }

    // ASCOM: SensorDescription works while disconnected. The feed decides which sensors exist, so a sensor it has not
    // reported is unknown until a Connect asks; a Disconnect or a loss does not unlearn one it has.
    std::string get_sensor_description(std::string_view property_name) const override {
        const std::string key = normalize_property_name(std::string(property_name));
        if (!is_ascom_sensor_name(key)) {
            throw AlpacaException("Unknown sensor property", AlpacaError::InvalidValue);
        }
        const auto description = property_descriptions_.find(key);
        // supported_properties_ is mutated by the poll thread under data_mutex_;
        // every read must hold the same lock.
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (description != property_descriptions_.end()) {
            if (supported_properties_.count(key)) return description->second;
            require_connected_locked();
        }
        throw AlpacaException("Sensor not implemented", AlpacaError::PropertyNotImplemented);
    }

    // Decision 0009 rule 1, issue #1984: a failed Refresh reaches the caller and does not count towards the latch (only
    // the poll's fetches do); a good one clears a standing fault like a good poll.
    void refresh() override {
        require_connected();
        SensorSnapshot snapshot = fetch_snapshot();
        bool restored = false;
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            require_connected_locked();  // lost or disconnected during the fetch: serve nothing
            restored = commit_snapshot_locked(snapshot) && link_health_.on_reply();
        }
        if (restored) {
            ALPACA_LOG_INFO(kDriverComponent, "WeeWX feed restored: Refresh answered");
        }
    }

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return link_lost_at_.consume();
    }

    // The test seams, for seams_for_testing().
    WeeWxObservingConditionsSeams& seams() { return seams_; }

private:
    // NotConnected before a NotImplemented answer (ASCOM contract precedence).
    void require_connected() const {
        if (!get_connected()) {
            std::lock_guard<std::mutex> lock(data_mutex_);
            throw AlpacaException(not_connected_text_locked(), AlpacaError::NotConnected);
        }
    }

    // The re-check under data_mutex_: the poll drops connected_ under this lock when it loses the feed.
    void require_connected_locked() const {
        if (!connected_.load()) {
            throw AlpacaException(not_connected_text_locked(), AlpacaError::NotConnected);
        }
    }

    // After a loss the kept fault says why; after a Disconnect (which resets it) the plain text.
    std::string not_connected_text_locked() const {
        if (link_health_.faulted()) {
            return "WeeWX feed lost (" + link_health_.fault() + "); Connect again when it answers";
        }
        return "Device not connected";
    }

    // Decision 0009 rule 1: while the fault is latched the last good values are not served.
    void require_not_faulted_locked() const {
        if (link_health_.faulted()) {
            throw AlpacaException("WeeWX feed communications compromised: " + link_health_.fault(),
                                  AlpacaError::DriverException);
        }
    }

    double get_value_or_nan(double SensorSnapshot::*member, std::string_view property) const {
        require_connected();
        std::lock_guard<std::mutex> lock(data_mutex_);
        require_connected_locked();  // the poll may have lost the feed since the check above
        const std::string key = normalize_property_name(std::string(property));
        if (!supported_properties_.count(key)) {
            throw AlpacaException("Sensor not implemented", AlpacaError::PropertyNotImplemented);
        }
        require_not_faulted_locked();
        // DriverException, not ValueNotSet: a safety monitor has no rule for a sensor with no value.
        if (const auto refusal = last_snapshot_.refused.find(key); refusal != last_snapshot_.refused.end()) {
            throw AlpacaException(refusal->second, AlpacaError::DriverException);
        }
        const double value = last_snapshot_.*member;
        if (!std::isfinite(value)) {
            throw AlpacaException("Value not set", AlpacaError::ValueNotSet);
        }
        return value;
    }

    void rebuild_supported_properties_locked(const SensorSnapshot& snapshot) {
        // Only add sensors that have data — never remove, so sensors that gain
        // data at runtime (e.g. SQM after sunset) become permanently supported.
        if (std::isfinite(snapshot.temperature_c))     supported_properties_.insert("temperature");
        if (std::isfinite(snapshot.humidity))          supported_properties_.insert("humidity");
        if (std::isfinite(snapshot.dewpoint_c))        supported_properties_.insert("dewpoint");
        if (std::isfinite(snapshot.wind_speed_ms))     supported_properties_.insert("windspeed");
        if (std::isfinite(snapshot.pressure_hpa))      supported_properties_.insert("pressure");
        if (std::isfinite(snapshot.sky_quality))       supported_properties_.insert("skyquality");
        if (std::isfinite(snapshot.sky_temperature_c)) supported_properties_.insert("skytemperature");
        // The station has a sensor whose unit is refused: its getter says why, not NotImplemented.
        for (const auto& entry : snapshot.refused) supported_properties_.insert(entry.first);
    }

    void update_property_timestamp_locked(std::string_view property, double value,
                                          const util::ObservationAge::Stamp& stamp) {
        if (!std::isfinite(value)) {
            return;
        }
        property_last_update_[normalize_property_name(std::string(property))] = stamp;
    }

    // Returns false, and keeps what is served, when the served reading comes from a fetch that started later: a slow
    // Refresh never puts an older reading over a newer poll's, nor the other way round (#3922).
    bool commit_snapshot_locked(const SensorSnapshot& snapshot) {
        if (snapshot.fetch_serial < last_snapshot_.fetch_serial) {
            return false;
        }
        last_snapshot_ = snapshot;
        rebuild_supported_properties_locked(snapshot);
        const auto stamp = observation_age_.on_fetch(snapshot.observed_epoch_s, snapshot.fetched, clock_.now());
        update_property_timestamp_locked("temperature", snapshot.temperature_c, stamp);
        update_property_timestamp_locked("humidity", snapshot.humidity, stamp);
        update_property_timestamp_locked("dewpoint", snapshot.dewpoint_c, stamp);
        update_property_timestamp_locked("windspeed", snapshot.wind_speed_ms, stamp);
        update_property_timestamp_locked("pressure", snapshot.pressure_hpa, stamp);
        update_property_timestamp_locked("skyquality", snapshot.sky_quality, stamp);
        update_property_timestamp_locked("skytemperature", snapshot.sky_temperature_c, stamp);
        return true;
    }

    // The feed through the HTTP seam (decision 0023). It bounds the body, the schemes and the call time; an
    // HTTP error status is a failed fetch here.
    SensorSnapshot fetch_snapshot() {
        const std::uint64_t serial = fetch_serial_.fetch_add(1) + 1;
        const util::HttpResponse response = http_->get(config_.url, config_.timeout);
        if (response.status >= 400) {
            throw AlpacaException("HTTP request returned status " + std::to_string(response.status),
                                  AlpacaError::DriverException);
        }
        SensorSnapshot snapshot = parse_snapshot(response.body, std::chrono::system_clock::now());
        snapshot.fetch_serial = serial;
        return snapshot;
    }

    // Decision 0006 rule 1: the poll is a slot body. set_connected() runs under
    // transition_mutex_, so a start never races a stop.
    void start_polling() {
        poll_op_.start([this](util::OperationContext& ctx) { poll_loop(ctx); });
    }

    void stop_polling() { poll_op_.cancel_all_and_join(); }

    void poll_loop(util::OperationContext& ctx) {
        do {
            std::optional<SensorSnapshot> snapshot;
            std::string failure;
            try {
                snapshot = fetch_snapshot();
            } catch (const std::exception& e) {
                failure = e.what();
            } catch (...) {
                failure = "WeeWX fetch failed";
            }
            if (ctx.stop_reason() != util::StopReason::None) {
                return;  // a Disconnect stopped this poll during the fetch: it changes nothing
            }
            if (snapshot) {
                note_poll_reply(*snapshot);
            } else if (note_poll_failure(failure)) {
                return;  // decision 0009 rule 4: a lost feed's poll ends; only the client's Connect starts another
            }
        } while (ctx.wait_for(config_.poll_interval));
    }

    void note_poll_reply(const SensorSnapshot& snapshot) {
        bool restored = false;
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            restored = commit_snapshot_locked(snapshot) && link_health_.on_reply();
        }
        if (restored) {
            ALPACA_LOG_INFO(kDriverComponent, "WeeWX feed restored: the poll answered again");
        }
    }

    // Decision 0009 point 2(b): this driver's staleness bound is longer than util::kLinkStalenessBound. The feed is
    // fetched once per poll_interval (15 minutes by default), so after the latch no fetch can answer within 30 s: the
    // default bound would lose the feed at the very next failed poll. Two poll intervals give the feed two more polls
    // after the latch, and the bound is never shorter than the default (nor than the three-poll latch it follows).
    std::chrono::nanoseconds loss_bound() const {
        return std::max<std::chrono::nanoseconds>(util::kLinkStalenessBound, 2 * config_.poll_interval);
    }

    // Decision 0009 rules 1 to 3, issue #1984: every failed poll fetch (an HTTP error, a status of 400 or more, a body
    // that does not parse) counts as one failed exchange, none of them a loss by itself; the third in a row latches
    // the fault, stamped on the task clock, and a fault standing past loss_bound() is a lost feed. Returns true when
    // this failure lost it.
    bool note_poll_failure(const std::string& reason) {
        const auto now = clock_.now();
        std::optional<std::string> latched;
        int failures = 0;
        bool lost = false;
        std::string fault;
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            latched = link_health_.note_failure(reason, kFailuresToLatch, now);
            failures = link_health_.consecutive_failures();
            if (link_health_.fault_stale(now, loss_bound())) {
                lose_feed_locked();
                lost = true;
            }
            fault = link_health_.fault();
        }
        if (lost) {
            link_lost_at_.note(now);  // rule 3: stamped once, on the task clock, by the poll that lost the feed
            const auto bound_s = std::chrono::duration_cast<std::chrono::seconds>(loss_bound()).count();
            ALPACA_LOG_ERROR(kDriverComponent, "WeeWX feed lost: no good fetch for " + std::to_string(bound_s) +
                                                   " s after the fault latched (" + fault +
                                                   "); Connected is false until the client connects again");
        } else if (latched) {
            ALPACA_LOG_ERROR(kDriverComponent, "WeeWX feed faulted: " + *latched);
        } else {
            ALPACA_LOG_WARN(kDriverComponent, "Polling failed (" + std::to_string(failures) + " in a row): " + reason);
        }
        return lost;
    }

    // Decision 0009 rule 3: Connected false (every member then throws NotConnected and DeviceState is empty); there is
    // no transport to close, so the cached snapshot and per-sensor times are dropped and the next Connect starts clean.
    // The fault text stays for get_link_fault() (rule 5); the loss stamp stays until the next Connect.
    void lose_feed_locked() {
        connected_.store(false);
        last_snapshot_ = SensorSnapshot{};
        property_last_update_.clear();
    }

    int device_number_;
    WeeWxObservingConditionsSeams seams_;  // test seams, bound in the constructor; empty in production
    WeeWxHttpConfig config_;
    std::shared_ptr<util::HttpClient> http_;
    // The fault stamp, the loss bound and an observation's age (decision 0005); the poll waits on it through poll_op_.
    util::TaskClock& clock_;

    std::atomic<bool> connected_;
    std::atomic<std::uint64_t> fetch_serial_{0};  // fetches started, by the Connect, the poll and Refresh

    // A leaf: guards the snapshot, the sensor sets and link_health_; never held across a fetch.
    mutable std::mutex data_mutex_;
    util::PolledLinkHealth link_health_;  // decision 0009: the poll's fault latch, stamped on clock_
    util::LinkLostStamp link_lost_at_;  // decision 0009 rule 3: when the feed was lost, on clock_; consumed by Connect
    SensorSnapshot last_snapshot_{};
    std::unordered_map<std::string, util::ObservationAge::Stamp> property_last_update_;
    util::ObservationAge observation_age_;  // kept across a Disconnect and a loss: an old observation stays old
    std::unordered_set<std::string> supported_properties_;
    const std::unordered_map<std::string, std::string> property_descriptions_ = {
        {"temperature", "Outdoor temperature (WeeWX outTemp)"},
        {"humidity", "Outdoor humidity (WeeWX outHumidity)"},
        {"dewpoint", "Dew point (WeeWX dewpoint)"},
        {"windspeed", "Wind speed (WeeWX wind_speed)"},
        {"pressure", "Pressure at the station (WeeWX pressure)"},
        {"skyquality", "Sky quality (WeeWX sqm)"},
        {"skytemperature", "Sky sensor temperature (WeeWX sqmTemp)"}};

    // Guards set_connected() against a concurrent set_connected() only (#528).
    std::mutex transition_mutex_;
    // Last, so the slot is destroyed (and its body joined) before anything the body touches.
    util::OperationGeneration poll_generation_;
    util::AsyncOperation poll_op_;
};

} // namespace

std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(ObservingConditionsDriver& driver) {
    return dynamic_cast<WeeWxObservingConditionsDriver&>(driver).consume_link_lost_at_for_testing();
}

WeeWxObservingConditionsSeams& seams_for_testing(ObservingConditionsDriver& driver) {
    return dynamic_cast<WeeWxObservingConditionsDriver&>(driver).seams();
}

std::chrono::system_clock::time_point parse_weewx_timestamp_for_testing(std::string_view payload,
                                                                        std::chrono::system_clock::time_point fetched) {
    const SensorSnapshot snapshot = parse_snapshot(payload, fetched);
    const auto stamp = util::ObservationAge().on_fetch(snapshot.observed_epoch_s, snapshot.fetched, {});
    return std::chrono::system_clock::time_point(
        std::chrono::duration_cast<std::chrono::system_clock::duration>(std::chrono::duration<double>(stamp.at_s)));
}

std::optional<WeeWxCurrentValues> parse_weewx_current(std::string_view payload) {
    try {
        SensorSnapshot snapshot = parse_snapshot(payload, std::chrono::system_clock::now());
        return to_values(snapshot);
    } catch (const AlpacaException&) {
        return std::nullopt;
    }
}

std::unique_ptr<ObservingConditionsDriver> create_weewx_observingconditions(int device_number,
                                                                            const WeeWxHttpConfig& config,
                                                                            util::TaskClock& clock) {
    return create_weewx_observingconditions(device_number, config,
                                            util::make_curl_http_client("AlpacaBridge-WeeWX/1.0"), clock);
}

std::unique_ptr<ObservingConditionsDriver> create_weewx_observingconditions(int device_number,
                                                                            const WeeWxHttpConfig& config,
                                                                            std::shared_ptr<util::HttpClient> http) {
    return create_weewx_observingconditions(device_number, config, std::move(http), util::default_task_clock());
}

std::unique_ptr<ObservingConditionsDriver> create_weewx_observingconditions(int device_number,
                                                                            const WeeWxHttpConfig& config,
                                                                            std::shared_ptr<util::HttpClient> http,
                                                                            util::TaskClock& clock) {
    return std::make_unique<WeeWxObservingConditionsDriver>(device_number, config, std::move(http), clock);
}

} // namespace alpacacore::vendor::weewx
