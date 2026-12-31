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
#include <alpacacore/vendor/openweather/openweather_observingconditions_driver.h>
#include <alpacacore/version.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <limits>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <unordered_map>
#include <unordered_set>

namespace alpacacore::vendor::openweather {

namespace {

constexpr const char* kDriverComponent = "OpenWeather";
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

// Decision 0009 rule 1: three failed poll fetches in a row latch the link fault, the count every polled driver in the
// decision 0009 Adoption table uses.
constexpr int kFailuresToLatch = 3;

// Takes its copy by value and edits it in place (#2894, as in the WeeWX driver).
std::string normalize_property_name(std::string name) {
    name.erase(std::remove_if(name.begin(), name.end(), [](unsigned char ch) { return !std::isalnum(ch); }),
               name.end());
    for (char& ch : name) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    return name;
}

// The sensor names IObservingConditions defines, normalized. A name outside this set is InvalidValue; one inside it
// that OpenWeather does not serve is NotImplemented.
bool is_ascom_sensor_name(const std::string& normalized) {
    static const std::unordered_set<std::string> kSensorNames = {
        "cloudcover",     "dewpoint", "humidity",    "pressure",      "rainrate", "skybrightness", "skyquality",
        "skytemperature", "starfwhm", "temperature", "winddirection", "windgust", "windspeed"};
    return kSensorNames.count(normalized) != 0;
}

// The body of the first object value of "key" (between its braces). The first occurrence of a key need not hold an
// object: "weather":[{"main":"Clouds"}] comes before "main":{...}, so a key whose value is not an object is skipped.
// A brace inside a string does not count (#3483, the WeeWX parser's sibling), and a string that never closes is a
// cut-off reply.
std::optional<std::string_view> object_block(std::string_view payload, std::string_view key) {
    const std::string target = "\"" + std::string(key) + "\"";
    for (auto key_pos = payload.find(target); key_pos != std::string_view::npos;
         key_pos = payload.find(target, key_pos + target.size())) {
        auto i = key_pos + target.size();
        while (i < payload.size() && (std::isspace(static_cast<unsigned char>(payload[i])) || payload[i] == ':')) {
            ++i;
        }
        if (i >= payload.size() || payload[i] != '{') {
            continue;
        }
        int depth = 0;
        bool in_string = false;
        for (auto j = i; j < payload.size(); ++j) {
            if (in_string) {
                if (payload[j] == '\\') {
                    ++j;  // the escaped character
                } else if (payload[j] == '"') {
                    in_string = false;
                }
            } else if (payload[j] == '"') {
                in_string = true;
            } else if (payload[j] == '{') {
                ++depth;
            } else if (payload[j] == '}' && --depth == 0) {
                return payload.substr(i + 1, j - i - 1);
            }
        }
        return std::nullopt;  // the object never closes: a cut-off reply
    }
    return std::nullopt;
}

// The number value of "key" in `block`, or NaN when the key is missing or its value is not a number.
double number_field(std::string_view block, std::string_view key) {
    const std::string target = "\"" + std::string(key) + "\"";
    const auto key_pos = block.find(target);
    if (key_pos == std::string_view::npos) {
        return kNaN;
    }
    auto i = key_pos + target.size();
    while (i < block.size() && (std::isspace(static_cast<unsigned char>(block[i])) || block[i] == ':')) {
        ++i;
    }
    const std::string rest(block.substr(i, 32));
    char* end = nullptr;
    const double value = std::strtod(rest.c_str(), &end);
    return end == rest.c_str() ? kNaN : value;
}

// The rate in mm/h of the precipitation block "key" (rain or snow): its 1h member, else the mean rate of its 3h total.
// OpenWeather leaves the block out while there is none, so no block is 0; a block with no number in it is NaN.
double precipitation_rate(std::string_view payload, std::string_view key) {
    const auto block = object_block(payload, key);
    if (!block) {
        return 0.0;
    }
    const double one_hour = number_field(*block, "1h");
    return std::isfinite(one_hour) ? one_hour : number_field(*block, "3h") / 3.0;
}

struct Sensor {
    const char* key;  // normalized ASCOM name
    double OpenWeatherCurrentValues::*member;
    const char* description;
};

const std::array<Sensor, 9> kSensors{{
    {"temperature", &OpenWeatherCurrentValues::temperature_c, "Air temperature (OpenWeather main.temp)"},
    {"humidity", &OpenWeatherCurrentValues::humidity, "Relative humidity (OpenWeather main.humidity)"},
    {"dewpoint", &OpenWeatherCurrentValues::dewpoint_c, "Dew point, computed from temperature and humidity"},
    {"pressure", &OpenWeatherCurrentValues::pressure_hpa, "Pressure at ground level (OpenWeather main.grnd_level)"},
    {"windspeed", &OpenWeatherCurrentValues::wind_speed_ms, "Wind speed (OpenWeather wind.speed)"},
    {"winddirection", &OpenWeatherCurrentValues::wind_direction_deg, "Wind direction (OpenWeather wind.deg)"},
    {"windgust", &OpenWeatherCurrentValues::wind_gust_ms, "Wind gust (OpenWeather wind.gust)"},
    {"cloudcover", &OpenWeatherCurrentValues::cloud_cover_pct, "Model cloud cover (OpenWeather clouds.all)"},
    {"rainrate", &OpenWeatherCurrentValues::rain_rate_mmh, "Rain and snow rate (OpenWeather rain and snow)"},
}};

const Sensor& sensor(std::string_view key) {
    return *std::find_if(kSensors.begin(), kSensors.end(), [key](const Sensor& s) { return key == s.key; });
}

struct Snapshot {
    OpenWeatherCurrentValues values{kNaN, kNaN, kNaN, kNaN, kNaN, kNaN, kNaN, kNaN, kNaN, kNaN};
    std::chrono::system_clock::time_point fetched{};
    std::uint64_t fetch_serial{0};  // the order the fetches started in; a later one is newer
};

class OpenWeatherObservingConditionsDriver final : public ObservingConditionsDriver,
                                                   protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    OpenWeatherObservingConditionsDriver(int device_number, OpenWeatherConfig config,
                                         std::shared_ptr<util::HttpClient> http, util::TaskClock& clock)
        : AsyncConnectable(kDriverComponent),
          device_number_(device_number),
          config_(std::move(config)),
          http_(std::move(http)),
          clock_(clock),
          connected_(false),
          poll_op_("OpenWeather poll", poll_generation_, clock) {
        if (config_.api_key.empty()) {
            throw AlpacaException("OpenWeather API key is required", AlpacaError::InvalidValue);
        }
        if (!http_) {
            throw AlpacaException("OpenWeather HTTP client is required", AlpacaError::InvalidValue);
        }
    }

    ~OpenWeatherObservingConditionsDriver() override {
        // Blocks new connection tasks, then joins the in-flight one: first, before members the task touches go away.
        shutdown_connection();
        stop_polling();
    }

    int get_device_number() const override { return device_number_; }

    std::string get_name() const override { return "OpenWeather Current Weather"; }

    DeviceType get_device_type() const override { return DeviceType::ObservingConditions; }

    std::string fallback_unique_id() const override { return "OPENWEATHER_OC_" + std::to_string(device_number_); }

    std::string get_description() const override {
        char buf[96];
        std::snprintf(buf, sizeof(buf), "OpenWeather current weather at %.4f, %.4f", config_.latitude,
                      config_.longitude);
        return buf;
    }

    std::string get_driver_info() const override { return "AlpacaCore OpenWeather ObservingConditions Driver"; }

    std::string get_driver_version() const override { return alpacacore::kVersion; }

    int get_interface_version() const override { return 2; }

    bool get_connected() const override { return connected_.load(); }

    ALPACA_ASYNC_CONNECT_FORWARDERS()

    // Decision 0009 rule 5: the latched fault while the feed is faulted, kept after a loss until the next Connect or
    // Disconnect; empty once a fetch has answered.
    std::string get_link_fault() const override {
        std::lock_guard<std::mutex> lock(data_mutex_);
        return link_health_.fault();
    }

    void set_connected(bool connected) override {
        // Serialize whole transitions against each other (#528); the getters stay free.
        std::lock_guard<std::mutex> transition(transition_mutex_);
        if (!connected && record_disconnect_if_connect_in_flight(connected_.load())) {
            return;
        }
        if (connected && consume_pending_disconnect(connected_.load())) {
            return;
        }
        if (connected) {
            if (connected_.load()) {
                return;  // idempotent: connected, and the poll is running
            }
            // Decision 0009 rule 4: only this Connect relinks a lost feed. Join the poll that declared the loss so
            // start_polling() below starts a fresh one.
            stop_polling();
            {
                std::lock_guard<std::mutex> lock(data_mutex_);
                link_health_.reset();  // rule 5: the kept fault text ends at the next Connect
            }
            (void)link_lost_at_.consume();               // the relink consumes the loss stamp (decision 0009 rule 3)
            const Snapshot snapshot = fetch_snapshot();  // a refused key fails the Connect with OpenWeather's reason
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

    // OpenWeather serves one current value per field, so the only valid AveragePeriod is 0.
    double get_average_period() const override { return 0.0; }

    void set_average_period(double period) override {
        if (period != 0.0) {
            throw AlpacaException("AveragePeriod must be 0: OpenWeather readings are instantaneous",
                                  AlpacaError::InvalidValue);
        }
    }

    double get_cloud_cover() const override { return value("cloudcover"); }
    double get_dew_point() const override { return value("dewpoint"); }
    double get_humidity() const override { return value("humidity"); }
    double get_pressure() const override { return value("pressure"); }
    double get_rain_rate() const override { return value("rainrate"); }
    double get_sky_brightness() const override { return not_implemented("SkyBrightness"); }
    double get_sky_quality() const override { return not_implemented("SkyQuality"); }
    double get_sky_temperature() const override { return not_implemented("SkyTemperature"); }
    double get_star_fwhm() const override { return not_implemented("StarFWHM"); }
    double get_temperature() const override { return value("temperature"); }
    double get_wind_direction() const override { return value("winddirection"); }
    double get_wind_gust() const override { return value("windgust"); }
    double get_wind_speed() const override { return value("windspeed"); }

    double get_time_since_last_update(std::string_view property_name) const override {
        const std::string key = normalize_property_name(std::string(property_name));
        if (!key.empty() && !is_ascom_sensor_name(key)) {
            throw AlpacaException("Unknown sensor property", AlpacaError::InvalidValue);
        }
        // Parameter validation precedes the connection check (ASCOM contract).
        require_connected();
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
            require_supported_locked(key);
            require_not_faulted_locked();
            // A sensor stays supported across a loss, but the loss drops its time: until the reconnected feed
            // reports it again it has none (-1).
            const auto it = property_last_update_.find(key);
            if (it != property_last_update_.end()) {
                age = it->second.age_s(now, task_now);
            }
        }
        return age.value_or(-1.0);
    }

    std::string get_sensor_description(std::string_view property_name) const override {
        const std::string key = normalize_property_name(std::string(property_name));
        if (!is_ascom_sensor_name(key)) {
            throw AlpacaException("Unknown sensor property", AlpacaError::InvalidValue);
        }
        require_connected();
        std::lock_guard<std::mutex> lock(data_mutex_);
        require_supported_locked(key);
        return sensor(key).description;
    }

    // Decision 0009 rule 1: a failed Refresh reaches the caller and does not count towards the latch (only the poll's
    // fetches do); a good one clears a standing fault like a good poll.
    void refresh() override {
        require_connected();
        const Snapshot snapshot = fetch_snapshot();
        bool restored = false;
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            require_connected_locked();  // lost or disconnected during the fetch: serve nothing
            restored = commit_snapshot_locked(snapshot) && link_health_.on_reply();
        }
        if (restored) {
            ALPACA_LOG_INFO(kDriverComponent, "OpenWeather feed restored: Refresh answered");
        }
    }

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return link_lost_at_.consume();
    }

    void set_poll_spawn_for_testing(std::function<std::thread(std::function<void()>)> spawn) {
        poll_op_.set_spawn_for_testing(std::move(spawn));
    }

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
            return "OpenWeather feed lost (" + link_health_.fault() + "); Connect again when it answers";
        }
        return "Device not connected";
    }

    // Decision 0009 rule 1: while the fault is latched the last good values are not served.
    void require_not_faulted_locked() const {
        if (link_health_.faulted()) {
            throw AlpacaException("OpenWeather feed communications compromised: " + link_health_.fault(),
                                  AlpacaError::DriverException);
        }
    }

    void require_supported_locked(const std::string& key) const {
        if (!supported_properties_.count(key)) {
            throw AlpacaException("Sensor not implemented: OpenWeather has not reported it",
                                  AlpacaError::PropertyNotImplemented);
        }
    }

    double not_implemented(const char* name) const {
        require_connected();
        throw AlpacaException(std::string(name) + " not implemented: OpenWeather does not provide it",
                              AlpacaError::PropertyNotImplemented);
    }

    double value(const char* key) const {
        require_connected();
        std::lock_guard<std::mutex> lock(data_mutex_);
        require_connected_locked();  // the poll may have lost the feed since the check above
        require_supported_locked(key);
        require_not_faulted_locked();
        const double v = last_snapshot_.values.*(sensor(key).member);
        if (!std::isfinite(v)) {
            throw AlpacaException("Value not set: not in the last OpenWeather reply", AlpacaError::ValueNotSet);
        }
        return v;
    }

    // Only add sensors that have had a value, never remove them: a gust that OpenWeather reports only on a windy
    // night becomes supported for good (the WeeWX rule). Each sensor's time is the OBSERVATION time OpenWeather reports
    // for its value (dt), not the fetch time: a fetch of an unchanged observation must not reset TimeSinceLastUpdate.
    // Returns false, and keeps what is served, when the served reply comes from a fetch that started later: a slow
    // Refresh never puts an older reply over a newer poll's, nor the other way round (#3922).
    bool commit_snapshot_locked(const Snapshot& snapshot) {
        if (snapshot.fetch_serial < last_snapshot_.fetch_serial) {
            return false;
        }
        last_snapshot_ = snapshot;
        const auto stamp = observation_age_.on_fetch(snapshot.values.observed_epoch_s, snapshot.fetched, clock_.now());
        for (const Sensor& s : kSensors) {
            if (std::isfinite(snapshot.values.*(s.member))) {
                supported_properties_.insert(s.key);
                property_last_update_[s.key] = stamp;
            }
        }
        return true;
    }

    // The feed through the HTTP seam (decision 0023), which bounds the body, the schemes and the call time. No text
    // here names the URL: it carries the key (decision 0007 rule 8).
    Snapshot fetch_snapshot() {
        const std::uint64_t serial = fetch_serial_.fetch_add(1) + 1;
        const util::HttpResponse response = http_->get(openweather_request_url(config_), config_.timeout);
        if (response.status == 401) {
            throw AlpacaException(
                "OpenWeather refused the API key (HTTP 401); a new key can take two hours to "
                "activate",
                AlpacaError::DriverException);
        }
        if (response.status == 429) {
            throw AlpacaException("OpenWeather call limit reached (HTTP 429); raise pollIntervalSeconds",
                                  AlpacaError::DriverException);
        }
        if (response.status >= 400) {
            throw AlpacaException("OpenWeather answered HTTP " + std::to_string(response.status),
                                  AlpacaError::DriverException);
        }
        const auto values = parse_openweather_current(response.body);
        if (!values) {
            throw AlpacaException("OpenWeather reply carries no current weather", AlpacaError::DriverException);
        }
        return Snapshot{*values, std::chrono::system_clock::now(), serial};
    }

    // Decision 0006 rule 1: the poll is a slot body. set_connected() runs under transition_mutex_, so a start never
    // races a stop.
    void start_polling() {
        poll_op_.start([this](util::OperationContext& ctx) { poll_loop(ctx); });
    }

    void stop_polling() { poll_op_.cancel_all_and_join(); }

    // Unlike WeeWX, the first fetch of a poll waits a full interval: the Connect has just fetched, and a second call
    // at once spends the free plan's call budget for nothing.
    void poll_loop(util::OperationContext& ctx) {
        while (ctx.wait_for(config_.poll_interval)) {
            std::optional<Snapshot> snapshot;
            std::string failure;
            try {
                snapshot = fetch_snapshot();
            } catch (const std::exception& e) {
                failure = e.what();
            } catch (...) {
                failure = "OpenWeather fetch failed";
            }
            if (ctx.stop_reason() != util::StopReason::None) {
                return;  // a Disconnect stopped this poll during the fetch: it changes nothing
            }
            if (snapshot) {
                note_poll_reply(*snapshot);
            } else if (note_poll_failure(failure)) {
                return;  // decision 0009 rule 4: a lost feed's poll ends; only the client's Connect starts another
            }
        }
    }

    void note_poll_reply(const Snapshot& snapshot) {
        bool restored = false;
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            restored = commit_snapshot_locked(snapshot) && link_health_.on_reply();
        }
        if (restored) {
            ALPACA_LOG_INFO(kDriverComponent, "OpenWeather feed restored: the poll answered again");
        }
    }

    // Decision 0009 point 2(b), the WeeWX delta: the feed is fetched once per poll_interval, so after the latch no
    // fetch can answer within util::kLinkStalenessBound. Two poll intervals give the feed two more polls after the
    // latch, and the bound is never shorter than the default.
    std::chrono::nanoseconds loss_bound() const {
        return std::max<std::chrono::nanoseconds>(util::kLinkStalenessBound, 2 * config_.poll_interval);
    }

    // Decision 0009 rules 1 to 3: every failed poll fetch (no reply, a status of 400 or more, a reply that does not
    // parse) counts as one failed exchange, none of them a loss by itself; the third in a row latches the fault,
    // stamped on the task clock, and a fault standing past loss_bound() is a lost feed. Returns true when this
    // failure lost it. Only the poll reaches here, never a client request, so the WARNING below is allowed (decision
    // 0007 rule 9).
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
            ALPACA_LOG_ERROR(kDriverComponent, "OpenWeather feed lost: no good fetch for " + std::to_string(bound_s) +
                                                   " s after the fault latched (" + fault +
                                                   "); Connected is false until the client connects again");
        } else if (latched) {
            ALPACA_LOG_ERROR(kDriverComponent, "OpenWeather feed faulted: " + *latched);
        } else {
            ALPACA_LOG_WARN(kDriverComponent, "Polling failed (" + std::to_string(failures) + " in a row): " + reason);
        }
        return lost;
    }

    // Decision 0009 rule 3: Connected false; no transport to close, so the cached snapshot and the per-sensor times
    // are dropped and the next Connect starts clean. The fault text stays for get_link_fault() (rule 5); the loss stamp
    // stays until the next Connect.
    void lose_feed_locked() {
        connected_.store(false);
        last_snapshot_ = Snapshot{};
        property_last_update_.clear();
    }

    int device_number_;
    OpenWeatherConfig config_;
    std::shared_ptr<util::HttpClient> http_;
    // The fault stamp, the loss bound and an observation's age (decision 0005); the poll waits on it.
    util::TaskClock& clock_;

    std::atomic<bool> connected_;
    std::atomic<std::uint64_t> fetch_serial_{0};  // fetches started, by the Connect, the poll and Refresh

    // A leaf: guards the snapshot, the sensor sets and link_health_; never held across a fetch.
    mutable std::mutex data_mutex_;
    util::PolledLinkHealth link_health_;  // decision 0009: the poll's fault latch, stamped on clock_
    util::LinkLostStamp link_lost_at_;  // decision 0009 rule 3: when the feed was lost, on clock_; consumed by Connect
    Snapshot last_snapshot_{};
    std::unordered_map<std::string, util::ObservationAge::Stamp> property_last_update_;
    util::ObservationAge observation_age_;  // kept across a Disconnect and a loss: an old observation stays old
    std::unordered_set<std::string> supported_properties_;

    // Guards set_connected() against a concurrent set_connected() only (#528).
    std::mutex transition_mutex_;
    // Last, so the slot is destroyed (and its body joined) before anything the body touches.
    util::OperationGeneration poll_generation_;
    util::AsyncOperation poll_op_;
};

}  // namespace

std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(ObservingConditionsDriver& driver) {
    return dynamic_cast<OpenWeatherObservingConditionsDriver&>(driver).consume_link_lost_at_for_testing();
}

void set_poll_spawn_for_testing(ObservingConditionsDriver& driver,
                                std::function<std::thread(std::function<void()>)> spawn) {
    if (auto* openweather = dynamic_cast<OpenWeatherObservingConditionsDriver*>(&driver)) {
        openweather->set_poll_spawn_for_testing(std::move(spawn));
    }
}

double openweather_dew_point(double temperature_c, double humidity_pct) {
    if (!std::isfinite(temperature_c) || !std::isfinite(humidity_pct) || humidity_pct <= 0.0) {
        return kNaN;
    }
    constexpr double a = 17.62;
    constexpr double b = 243.12;
    const double gamma = std::log(humidity_pct / 100.0) + a * temperature_c / (b + temperature_c);
    return b * gamma / (a - gamma);
}

std::optional<OpenWeatherCurrentValues> parse_openweather_current(std::string_view payload) {
    const auto main = object_block(payload, "main");
    if (!main) {
        return std::nullopt;
    }
    OpenWeatherCurrentValues c{kNaN, kNaN, kNaN, kNaN, kNaN, kNaN, kNaN, kNaN, kNaN, kNaN};
    c.temperature_c = number_field(*main, "temp");
    c.humidity = number_field(*main, "humidity");
    c.pressure_hpa = number_field(*main, "grnd_level");
    c.dewpoint_c = openweather_dew_point(c.temperature_c, c.humidity);
    if (const auto wind = object_block(payload, "wind")) {
        c.wind_speed_ms = number_field(*wind, "speed");
        c.wind_direction_deg = number_field(*wind, "deg");
        c.wind_gust_ms = number_field(*wind, "gust");
    }
    if (const auto clouds = object_block(payload, "clouds")) {
        c.cloud_cover_pct = number_field(*clouds, "all");
    }
    // Rain and snow together (#3916). When one block has no number the other still counts while it falls. With nothing
    // falling, the rain block decides as before: on 7.0.x a snow block with no number does not unset the rate.
    const double rain = precipitation_rate(payload, "rain");
    const double snow = precipitation_rate(payload, "snow");
    const double known = (std::isfinite(rain) ? rain : 0.0) + (std::isfinite(snow) ? snow : 0.0);
    c.rain_rate_mmh = known > 0.0 ? known : rain;
    c.observed_epoch_s = number_field(payload, "dt");
    return c;
}

std::string openweather_request_url(const OpenWeatherConfig& config) {
    char coords[96];
    std::snprintf(coords, sizeof(coords), "?lat=%.5f&lon=%.5f", config.latitude, config.longitude);
    std::string key;
    for (unsigned char ch : config.api_key) {
        if (std::isalnum(ch)) {
            key.push_back(static_cast<char>(ch));
        }
    }
    return std::string(kOpenWeatherCurrentUrl) + coords + "&units=metric&appid=" + key;
}

std::unique_ptr<ObservingConditionsDriver> create_openweather_observingconditions(int device_number,
                                                                                  const OpenWeatherConfig& config,
                                                                                  util::TaskClock& clock) {
    return create_openweather_observingconditions(device_number, config,
                                                  util::make_curl_http_client("AlpacaBridge-OpenWeather/1.0"), clock);
}

std::unique_ptr<ObservingConditionsDriver> create_openweather_observingconditions(
    int device_number, const OpenWeatherConfig& config, std::shared_ptr<util::HttpClient> http) {
    return create_openweather_observingconditions(device_number, config, std::move(http), util::default_task_clock());
}

std::unique_ptr<ObservingConditionsDriver> create_openweather_observingconditions(
    int device_number, const OpenWeatherConfig& config, std::shared_ptr<util::HttpClient> http,
    util::TaskClock& clock) {
    return std::make_unique<OpenWeatherObservingConditionsDriver>(device_number, config, std::move(http), clock);
}

}  // namespace alpacacore::vendor::openweather
