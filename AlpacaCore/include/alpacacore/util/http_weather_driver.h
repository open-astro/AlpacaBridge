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

#pragma once

// The ObservingConditions driver of a weather service that is polled over HTTP: the poll, the fault latch, the link
// loss (decision 0009, the WeeWX policy) and the served snapshot. A service (OpenWeather, Open-Meteo) gives its
// request, its parser and its sensor list; everything else is here once.

#include <alpacacore/observingconditions_driver.h>
#include <alpacacore/util/http_client.h>
#include <alpacacore/util/task_clock.h>
#include <alpacacore/util/test_seams.h>

#include <chrono>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace alpacacore::util {

/// One reply in Alpaca units. A value the reply does not carry is NaN.
struct WeatherReading {
    double temperature_c = std::numeric_limits<double>::quiet_NaN();
    double humidity = std::numeric_limits<double>::quiet_NaN();
    double dewpoint_c = std::numeric_limits<double>::quiet_NaN();
    double pressure_hpa = std::numeric_limits<double>::quiet_NaN();  // at the site, not reduced to sea level
    double wind_speed_ms = std::numeric_limits<double>::quiet_NaN();
    double wind_direction_deg = std::numeric_limits<double>::quiet_NaN();  // 0 in calm air
    double wind_gust_ms = std::numeric_limits<double>::quiet_NaN();
    double cloud_cover_pct = std::numeric_limits<double>::quiet_NaN();
    double rain_rate_mmh = std::numeric_limits<double>::quiet_NaN();
    double observed_epoch_s = std::numeric_limits<double>::quiet_NaN();  // the time the values are for
};

/// A sensor the service can report.
struct WeatherSensor {
    std::string key;  // the ASCOM name in lower case, letters only
    double WeatherReading::*member;
    std::string description;
};

struct HttpWeatherService {
    std::string name;  // the service, in texts and as the log component: "OpenWeather"
    std::string device_name;
    std::string unique_id_prefix;
    double latitude = 0.0;
    double longitude = 0.0;
    std::chrono::seconds poll_interval{600};
    std::vector<WeatherSensor> sensors;
    /// One request and its parsed reply; throws AlpacaException for a refusal or a reply that is not current weather.
    /// Called from the connect thread, the poll thread and Refresh. No text it throws may name a URL that carries a
    /// key (decision 0007 rule 8).
    std::function<WeatherReading(HttpClient&)> fetch;
};

/// Test seams (issue #3888): each field replaces one thread factory.
struct HttpWeatherSeams {
    /// The poll slot, so a case can make the poll's start at the end of a Connect fail. Set it while no Connect is in
    /// flight.
    TestSpawn poll_spawn;
    /// The thread a connect or disconnect task runs on. A spawn that holds the task before it runs lets a case queue a
    /// Disconnect against a Connect still in flight. Set it before the first connect or disconnect.
    TestSpawn connection_spawn;
};

/// The driver over @p service, fetching through @p http (which must be thread-safe), its poll, link-fault stamp and
/// loss bound on @p clock.
std::unique_ptr<ObservingConditionsDriver> make_http_weather_driver(int device_number, HttpWeatherService service,
                                                                    std::shared_ptr<HttpClient> http, TaskClock& clock);

/// The seams of a driver from make_http_weather_driver() whose service is @p service_name. Throws std::bad_cast on any
/// other driver.
HttpWeatherSeams& http_weather_seams_for_testing(ObservingConditionsDriver& driver, std::string_view service_name);

/// Reads and clears the loss stamp (decision 0009 rule 3); nullopt when no loss was stamped. Same cast rule.
std::optional<TaskClock::clock::time_point> consume_http_weather_link_lost_at_for_testing(
    ObservingConditionsDriver& driver, std::string_view service_name);

/// Dew point (degrees C) from temperature (degrees C) and relative humidity (%), Magnus formula; NaN when either input
/// is missing or the humidity is not positive.
double magnus_dew_point(double temperature_c, double humidity_pct);

/// The body of the first object value of "key" in a JSON text (between its braces); nullopt when there is none or it
/// never closes. A key whose value is not an object is skipped.
std::optional<std::string_view> json_object_block(std::string_view payload, std::string_view key);

/// The number value of "key" in a JSON object body, or NaN when the key is missing or its value is not a number.
/// Takes the first "key" at any depth: where a nested object may hold the same key, pass that object's own block.
double json_number_field(std::string_view block, std::string_view key);

}  // namespace alpacacore::util
