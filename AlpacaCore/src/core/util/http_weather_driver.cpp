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
#include <alpacacore/util/http_weather_driver.h>
#include <alpacacore/util/link_health.h>
#include <alpacacore/util/logging.h>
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
#include <typeinfo>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace alpacacore::util {

namespace {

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
// that the service does not provide is NotImplemented.
bool is_ascom_sensor_name(const std::string& normalized) {
    static constexpr std::array<std::string_view, 13> kSensorNames = {
        "cloudcover",     "dewpoint", "humidity",    "pressure",      "rainrate", "skybrightness", "skyquality",
        "skytemperature", "starfwhm", "temperature", "winddirection", "windgust", "windspeed"};
    return std::find(kSensorNames.begin(), kSensorNames.end(), normalized) != kSensorNames.end();
}

struct Snapshot {
    WeatherReading values;
    std::chrono::system_clock::time_point timestamp{};
    std::uint64_t fetch_serial{0};  // the order the fetches started in; a later one is newer
};

// Stamp with the OBSERVATION time the service reports, not the fetch time: a fetch of an unchanged observation
// must not reset TimeSinceLastUpdate. The fetch time stands in when the reply carries none, or one ahead of the
// bridge clock (the WeeWX rule, issue #3025); the comparison runs on the double, so no epoch can overflow.
Snapshot to_snapshot(const WeatherReading& values, std::uint64_t fetch_serial) {
    Snapshot snapshot{values, std::chrono::system_clock::now(), fetch_serial};
    const double epoch = values.observed_epoch_s;
    if (epoch > 0.0 && epoch <= std::chrono::duration<double>(snapshot.timestamp.time_since_epoch()).count()) {
        snapshot.timestamp = std::chrono::system_clock::time_point(std::chrono::seconds(static_cast<long long>(epoch)));
    }
    return snapshot;
}

class HttpWeatherDriverImpl final : public ObservingConditionsDriver, protected alpacacore::AsyncConnectable {
public:
    // Issue #358: hand the connect-failure reason to the router.
    ALPACA_EXPOSE_CONNECT_ERROR()

    HttpWeatherDriverImpl(int device_number, HttpWeatherService service, std::shared_ptr<util::HttpClient> http,
                          util::TaskClock& clock)
        : AsyncConnectable(service.name),
          device_number_(device_number),
          service_(std::move(service)),
          http_(std::move(http)),
          clock_(clock),
          connected_(false),
          poll_op_(service_.name + " poll", poll_generation_, clock) {
        seams_.poll_spawn.bind(poll_op_);
        seams_.connection_spawn.bind_sink(
            [this](util::TestSpawn::Spawn spawn) { set_connection_spawn_for_testing(std::move(spawn)); });
        if (!http_) {
            throw AlpacaException(service_.name + " HTTP client is required", AlpacaError::InvalidValue);
        }
    }

    ~HttpWeatherDriverImpl() override {
        // Blocks new connection tasks, then joins the in-flight one: first, before members the task touches go away.
        shutdown_connection();
        stop_polling();
    }

    int get_device_number() const override { return device_number_; }

    std::string get_name() const override { return service_.device_name; }

    DeviceType get_device_type() const override { return DeviceType::ObservingConditions; }

    std::string fallback_unique_id() const override {
        return service_.unique_id_prefix + std::to_string(device_number_);
    }

    std::string get_description() const override {
        char buf[96];
        std::snprintf(buf, sizeof(buf), " current weather at %.4f, %.4f", service_.latitude, service_.longitude);
        return service_.name + buf;
    }

    std::string get_driver_info() const override {
        return "AlpacaCore " + service_.name + " ObservingConditions Driver";
    }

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
            // Decision 0009 rule 4: only this Connect relinks a lost feed. Join the poll that declared the loss so
            // start_polling() below starts a fresh one.
            stop_polling();
            {
                std::lock_guard<std::mutex> lock(data_mutex_);
                link_health_.reset();  // rule 5: the kept fault text ends at the next Connect
            }
            (void)link_lost_at_.consume();               // the relink consumes the loss stamp (decision 0009 rule 3)
            const Snapshot snapshot = fetch_snapshot();  // a refused request fails the Connect with its reason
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

    // The services give one current value per field, so the only valid AveragePeriod is 0.
    double get_average_period() const override { return 0.0; }

    void set_average_period(double period) override {
        if (period != 0.0) {
            throw AlpacaException("AveragePeriod must be 0: " + service_.name + " readings are instantaneous",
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
        std::optional<std::chrono::system_clock::time_point> last_update;
        if (key.empty()) {
            require_not_faulted_locked();
            // An empty name asks for the most recent update of any sensor.
            for (const auto& entry : property_last_update_) {
                if (!last_update || entry.second > *last_update) {
                    last_update = entry.second;
                }
            }
        } else {
            require_supported_locked(key);
            require_not_faulted_locked();
            // A sensor stays supported across a loss, but the loss drops its time: until the reconnected feed
            // reports it again it has none (-1).
            const auto it = property_last_update_.find(key);
            if (it != property_last_update_.end()) {
                last_update = it->second;
            }
        }
        if (!last_update) {
            return -1.0;
        }
        const std::chrono::duration<double> elapsed = std::chrono::system_clock::now() - *last_update;
        return elapsed.count();
    }

    // ASCOM: SensorDescription works while disconnected. The service may leave any value out of a reply, so a sensor it
    // has not reported is unknown until a Connect asks; a Disconnect or a loss does not unlearn one it has.
    std::string get_sensor_description(std::string_view property_name) const override {
        const std::string key = normalize_property_name(std::string(property_name));
        if (!is_ascom_sensor_name(key)) {
            throw AlpacaException("Unknown sensor property", AlpacaError::InvalidValue);
        }
        const auto known = find_sensor(key);
        if (known == nullptr) {
            throw AlpacaException("Sensor not implemented: " + service_.name + " does not provide it",
                                  AlpacaError::PropertyNotImplemented);
        }
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (!supported_properties_.count(key)) require_connected_locked();
        require_supported_locked(key);
        return known->description;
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
            ALPACA_LOG_INFO(service_.name, service_.name + " feed restored: Refresh answered");
        }
    }

    std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing() {
        return link_lost_at_.consume();
    }

    const std::string& service_name() const { return service_.name; }

    // The test seams, for http_weather_seams_for_testing().
    HttpWeatherSeams& seams() { return seams_; }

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
            return service_.name + " feed lost (" + link_health_.fault() + "); Connect again when it answers";
        }
        return "Device not connected";
    }

    // Decision 0009 rule 1: while the fault is latched the last good values are not served.
    void require_not_faulted_locked() const {
        if (link_health_.faulted()) {
            throw AlpacaException(service_.name + " feed communications compromised: " + link_health_.fault(),
                                  AlpacaError::DriverException);
        }
    }

    void require_supported_locked(const std::string& key) const {
        if (!supported_properties_.count(key)) {
            throw AlpacaException("Sensor not implemented: " + service_.name + " has not reported it",
                                  AlpacaError::PropertyNotImplemented);
        }
    }

    double not_implemented(const char* name) const {
        require_connected();
        throw AlpacaException(std::string(name) + " not implemented: " + service_.name + " does not provide it",
                              AlpacaError::PropertyNotImplemented);
    }

    double value(const char* key) const {
        require_connected();
        std::lock_guard<std::mutex> lock(data_mutex_);
        require_connected_locked();  // the poll may have lost the feed since the check above
        require_supported_locked(key);
        require_not_faulted_locked();
        const double v = last_snapshot_.values.*(find_sensor(key)->member);
        if (!std::isfinite(v)) {
            throw AlpacaException("Value not set: not in the last " + service_.name + " reply",
                                  AlpacaError::ValueNotSet);
        }
        return v;
    }

    // Only add sensors that have had a value, never remove them: a gust that the service reports only on a windy
    // night becomes supported for good (the WeeWX rule). Each sensor's time is the observation time of its value.
    // Returns false, and keeps what is served, when the served reply comes from a fetch that started later: a slow
    // Refresh never puts an older reply over a newer poll's, nor the other way round (#3922).
    bool commit_snapshot_locked(const Snapshot& snapshot) {
        if (snapshot.fetch_serial < last_snapshot_.fetch_serial) {
            return false;
        }
        last_snapshot_ = snapshot;
        for (const WeatherSensor& s : service_.sensors) {
            if (std::isfinite(snapshot.values.*(s.member))) {
                supported_properties_.insert(s.key);
                property_last_update_[s.key] = snapshot.timestamp;
            }
        }
        return true;
    }

    // The service's request and parser over the HTTP seam (decision 0023).
    Snapshot fetch_snapshot() {
        const std::uint64_t serial = fetch_serial_.fetch_add(1) + 1;
        return to_snapshot(service_.fetch(*http_), serial);
    }

    const WeatherSensor* find_sensor(std::string_view key) const {
        const auto it = std::find_if(service_.sensors.begin(), service_.sensors.end(),
                                     [key](const WeatherSensor& s) { return key == s.key; });
        return it == service_.sensors.end() ? nullptr : &*it;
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
        while (ctx.wait_for(service_.poll_interval)) {
            std::optional<Snapshot> snapshot;
            std::string failure;
            try {
                snapshot = fetch_snapshot();
            } catch (const std::exception& e) {
                failure = e.what();
            } catch (...) {
                failure = service_.name + " fetch failed";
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
            ALPACA_LOG_INFO(service_.name, service_.name + " feed restored: the poll answered again");
        }
    }

    // Decision 0009 point 2(b), the WeeWX delta: the feed is fetched once per poll_interval, so after the latch no
    // fetch can answer within util::kLinkStalenessBound. Two poll intervals give the feed two more polls after the
    // latch, and the bound is never shorter than the default.
    std::chrono::nanoseconds loss_bound() const {
        return std::max<std::chrono::nanoseconds>(util::kLinkStalenessBound, 2 * service_.poll_interval);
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
            ALPACA_LOG_ERROR(service_.name, service_.name + " feed lost: no good fetch for " + std::to_string(bound_s) +
                                                " s after the fault latched (" + fault +
                                                "); Connected is false until the client connects again");
        } else if (latched) {
            ALPACA_LOG_ERROR(service_.name, service_.name + " feed faulted: " + *latched);
        } else {
            ALPACA_LOG_WARN(service_.name, "Polling failed (" + std::to_string(failures) + " in a row): " + reason);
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
    HttpWeatherSeams seams_;  // test seams, bound in the constructor; empty in production
    const HttpWeatherService service_;
    std::shared_ptr<util::HttpClient> http_;
    util::TaskClock& clock_;  // the fault stamp and the loss bound (decision 0005); the poll waits on it

    std::atomic<bool> connected_;
    std::atomic<std::uint64_t> fetch_serial_{0};  // fetches started, by the Connect, the poll and Refresh

    // A leaf: guards the snapshot, the sensor sets and link_health_; never held across a fetch.
    mutable std::mutex data_mutex_;
    util::PolledLinkHealth link_health_;  // decision 0009: the poll's fault latch, stamped on clock_
    util::LinkLostStamp link_lost_at_;  // decision 0009 rule 3: when the feed was lost, on clock_; consumed by Connect
    Snapshot last_snapshot_{};
    std::unordered_map<std::string, std::chrono::system_clock::time_point> property_last_update_;
    std::unordered_set<std::string> supported_properties_;

    // Guards set_connected() against a concurrent set_connected() only (#528).
    std::mutex transition_mutex_;
    // Last, so the slot is destroyed (and its body joined) before anything the body touches.
    util::OperationGeneration poll_generation_;
    util::AsyncOperation poll_op_;
};

HttpWeatherDriverImpl& impl_of(ObservingConditionsDriver& driver, std::string_view service_name) {
    auto& impl = dynamic_cast<HttpWeatherDriverImpl&>(driver);
    if (impl.service_name() != service_name) throw std::bad_cast();
    return impl;
}

}  // namespace

std::unique_ptr<ObservingConditionsDriver> make_http_weather_driver(int device_number, HttpWeatherService service,
                                                                    std::shared_ptr<HttpClient> http,
                                                                    TaskClock& clock) {
    return std::make_unique<HttpWeatherDriverImpl>(device_number, std::move(service), std::move(http), clock);
}

HttpWeatherSeams& http_weather_seams_for_testing(ObservingConditionsDriver& driver, std::string_view service_name) {
    return impl_of(driver, service_name).seams();
}

std::optional<TaskClock::clock::time_point> consume_http_weather_link_lost_at_for_testing(
    ObservingConditionsDriver& driver, std::string_view service_name) {
    return impl_of(driver, service_name).consume_link_lost_at_for_testing();
}

double magnus_dew_point(double temperature_c, double humidity_pct) {
    if (!std::isfinite(temperature_c) || !std::isfinite(humidity_pct) || humidity_pct <= 0.0) {
        return kNaN;
    }
    constexpr double a = 17.62;
    constexpr double b = 243.12;
    const double gamma = std::log(humidity_pct / 100.0) + a * temperature_c / (b + temperature_c);
    return b * gamma / (a - gamma);
}

// The body of the first object value of "key" (between its braces). The first occurrence of a key need not hold an
// object: "weather":[{"main":"Clouds"}] comes before "main":{...}, so a key whose value is not an object is skipped.
// A brace inside a string does not count (#3483, the WeeWX parser's sibling), and a string that never closes is a
// cut-off reply.
std::optional<std::string_view> json_object_block(std::string_view payload, std::string_view key) {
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
double json_number_field(std::string_view block, std::string_view key) {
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

}  // namespace alpacacore::util
