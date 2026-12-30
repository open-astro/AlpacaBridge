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
#include <alpacacore/util/error_handling.h>
#include <alpacacore/util/http_client.h>
#include <alpacacore/util/http_weather_driver.h>
#include <alpacacore/vendor/openweather/openweather_observingconditions_driver.h>

#include <cctype>
#include <cmath>
#include <cstdio>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

namespace alpacacore::vendor::openweather {

namespace {

constexpr const char* kService = "OpenWeather";

// The rate in mm/h of the precipitation block "key" (rain or snow): its 1h member, else the mean rate of its 3h total.
// OpenWeather leaves the block out while there is none, so no block is 0; a block with no number in it is NaN.
double precipitation_rate(std::string_view payload, std::string_view key) {
    const auto block = util::json_object_block(payload, key);
    if (!block) {
        return 0.0;
    }
    const double one_hour = util::json_number_field(*block, "1h");
    return std::isfinite(one_hour) ? one_hour : util::json_number_field(*block, "3h") / 3.0;
}

// The reply through the HTTP seam (decision 0023), which bounds the body, the schemes and the call time. No text here
// names the URL: it carries the key (decision 0007 rule 8).
OpenWeatherCurrentValues fetch_current(util::HttpClient& http, const OpenWeatherConfig& config) {
    const util::HttpResponse response = http.get(openweather_request_url(config), config.timeout);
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
    return *values;
}

}  // namespace

std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(ObservingConditionsDriver& driver) {
    return util::consume_http_weather_link_lost_at_for_testing(driver, kService);
}

OpenWeatherObservingConditionsSeams& seams_for_testing(ObservingConditionsDriver& driver) {
    return util::http_weather_seams_for_testing(driver, kService);
}

double openweather_dew_point(double temperature_c, double humidity_pct) {
    return util::magnus_dew_point(temperature_c, humidity_pct);
}

std::optional<OpenWeatherCurrentValues> parse_openweather_current(std::string_view payload) {
    const auto main = util::json_object_block(payload, "main");
    if (!main) {
        return std::nullopt;
    }
    OpenWeatherCurrentValues c;
    c.temperature_c = util::json_number_field(*main, "temp");
    c.humidity = util::json_number_field(*main, "humidity");
    c.pressure_hpa = util::json_number_field(*main, "grnd_level");
    c.dewpoint_c = openweather_dew_point(c.temperature_c, c.humidity);
    if (const auto wind = util::json_object_block(payload, "wind")) {
        c.wind_speed_ms = util::json_number_field(*wind, "speed");
        // ASCOM: the direction of calm air is 0, whatever the last vane reading (#3922).
        c.wind_direction_deg = c.wind_speed_ms == 0.0 ? 0.0 : util::json_number_field(*wind, "deg");
        c.wind_gust_ms = util::json_number_field(*wind, "gust");
    }
    if (const auto clouds = util::json_object_block(payload, "clouds")) {
        c.cloud_cover_pct = util::json_number_field(*clouds, "all");
    }
    // Rain and snow together (#3916). When one block has no number the other still counts while it falls; with nothing
    // falling in the other the rate is unset, never 0.
    const double rain = precipitation_rate(payload, "rain");
    const double snow = precipitation_rate(payload, "snow");
    const double known = (std::isfinite(rain) ? rain : 0.0) + (std::isfinite(snow) ? snow : 0.0);
    c.rain_rate_mmh = known > 0.0 ? known : rain + snow;
    c.observed_epoch_s = util::json_number_field(payload, "dt");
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
    if (config.api_key.empty()) {
        throw AlpacaException("OpenWeather API key is required", AlpacaError::InvalidValue);
    }
    util::HttpWeatherService service;
    service.name = kService;
    service.device_name = "OpenWeather Current Weather";
    service.unique_id_prefix = "OPENWEATHER_OC_";
    service.latitude = config.latitude;
    service.longitude = config.longitude;
    service.poll_interval = config.poll_interval;
    service.sensors = {
        {"temperature", &util::WeatherReading::temperature_c, "Air temperature (OpenWeather main.temp)"},
        {"humidity", &util::WeatherReading::humidity, "Relative humidity (OpenWeather main.humidity)"},
        {"dewpoint", &util::WeatherReading::dewpoint_c, "Dew point, computed from temperature and humidity"},
        {"pressure", &util::WeatherReading::pressure_hpa, "Pressure at ground level (OpenWeather main.grnd_level)"},
        {"windspeed", &util::WeatherReading::wind_speed_ms, "Wind speed (OpenWeather wind.speed)"},
        {"winddirection", &util::WeatherReading::wind_direction_deg, "Wind direction (OpenWeather wind.deg)"},
        {"windgust", &util::WeatherReading::wind_gust_ms, "Wind gust (OpenWeather wind.gust)"},
        {"cloudcover", &util::WeatherReading::cloud_cover_pct, "Model cloud cover (OpenWeather clouds.all)"},
        {"rainrate", &util::WeatherReading::rain_rate_mmh, "Rain and snow rate (OpenWeather rain and snow)"},
    };
    service.fetch = [config](util::HttpClient& client) { return fetch_current(client, config); };
    return util::make_http_weather_driver(device_number, std::move(service), std::move(http), clock);
}

}  // namespace alpacacore::vendor::openweather
