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
#include <alpacacore/vendor/openmeteo/openmeteo_observingconditions_driver.h>

#include <cstdio>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

namespace alpacacore::vendor::openmeteo {

namespace {

constexpr const char* kService = "Open-Meteo";

util::WeatherReading fetch_current(util::HttpClient& http, const OpenMeteoConfig& config) {
    const util::HttpResponse response = http.get(openmeteo_request_url(config), config.timeout);
    if (response.status == 429) {
        throw AlpacaException("Open-Meteo call limit reached (HTTP 429); raise pollIntervalSeconds",
                              AlpacaError::DriverException);
    }
    if (response.status >= 400) {
        throw AlpacaException("Open-Meteo answered HTTP " + std::to_string(response.status),
                              AlpacaError::DriverException);
    }
    const auto values = parse_openmeteo_current(response.body);
    if (!values) {
        throw AlpacaException("Open-Meteo reply carries no current weather", AlpacaError::DriverException);
    }
    return *values;
}

}  // namespace

std::optional<util::WeatherReading> parse_openmeteo_current(std::string_view payload) {
    const auto current = util::json_object_block(payload, "current");
    if (!current) {
        return std::nullopt;
    }
    util::WeatherReading c;
    c.temperature_c = util::json_number_field(*current, "temperature_2m");
    c.humidity = util::json_number_field(*current, "relative_humidity_2m");
    c.dewpoint_c = util::json_number_field(*current, "dew_point_2m");
    c.pressure_hpa = util::json_number_field(*current, "surface_pressure");
    c.wind_speed_ms = util::json_number_field(*current, "wind_speed_10m");
    // ASCOM: the direction of calm air is 0 (#3922).
    c.wind_direction_deg = c.wind_speed_ms == 0.0 ? 0.0 : util::json_number_field(*current, "wind_direction_10m");
    c.wind_gust_ms = util::json_number_field(*current, "wind_gusts_10m");
    c.cloud_cover_pct = util::json_number_field(*current, "cloud_cover");
    if (const double interval_s = util::json_number_field(*current, "interval"); interval_s > 0.0) {
        c.rain_rate_mmh = util::json_number_field(*current, "precipitation") * 3600.0 / interval_s;
    }
    c.observed_epoch_s = util::json_number_field(*current, "time");
    return c;
}

std::string openmeteo_request_url(const OpenMeteoConfig& config) {
    char coords[96];
    std::snprintf(coords, sizeof(coords), "?latitude=%.5f&longitude=%.5f", config.latitude, config.longitude);
    return std::string(kOpenMeteoForecastUrl) + coords +
           "&current=temperature_2m,relative_humidity_2m,dew_point_2m,surface_pressure,cloud_cover,precipitation,"
           "wind_speed_10m,wind_direction_10m,wind_gusts_10m&wind_speed_unit=ms&timeformat=unixtime";
}

std::unique_ptr<ObservingConditionsDriver> create_openmeteo_observingconditions(int device_number,
                                                                                const OpenMeteoConfig& config,
                                                                                util::TaskClock& clock) {
    return create_openmeteo_observingconditions(device_number, config,
                                                util::make_curl_http_client("AlpacaBridge-OpenMeteo/1.0"), clock);
}

std::unique_ptr<ObservingConditionsDriver> create_openmeteo_observingconditions(int device_number,
                                                                                const OpenMeteoConfig& config,
                                                                                std::shared_ptr<util::HttpClient> http,
                                                                                util::TaskClock& clock) {
    util::HttpWeatherService service;
    service.name = kService;
    service.device_name = "Open-Meteo Current Weather";
    service.unique_id_prefix = "OPENMETEO_OC_";
    service.latitude = config.latitude;
    service.longitude = config.longitude;
    service.poll_interval = config.poll_interval;
    service.sensors = {
        {"temperature", &util::WeatherReading::temperature_c, "Model air temperature at 2 m (Open-Meteo)"},
        {"humidity", &util::WeatherReading::humidity, "Model relative humidity at 2 m (Open-Meteo)"},
        {"dewpoint", &util::WeatherReading::dewpoint_c, "Model dew point at 2 m (Open-Meteo)"},
        {"pressure", &util::WeatherReading::pressure_hpa, "Model pressure at ground level (Open-Meteo)"},
        {"windspeed", &util::WeatherReading::wind_speed_ms, "Model wind speed at 10 m (Open-Meteo)"},
        {"winddirection", &util::WeatherReading::wind_direction_deg, "Model wind direction at 10 m (Open-Meteo)"},
        {"windgust", &util::WeatherReading::wind_gust_ms, "Model wind gust at 10 m (Open-Meteo)"},
        {"cloudcover", &util::WeatherReading::cloud_cover_pct, "Model total cloud cover (Open-Meteo)"},
        {"rainrate", &util::WeatherReading::rain_rate_mmh, "Model rain and snow rate, as water (Open-Meteo)"},
    };
    service.fetch = [config](util::HttpClient& client) { return fetch_current(client, config); };
    return util::make_http_weather_driver(device_number, std::move(service), std::move(http), clock);
}

util::HttpWeatherSeams& seams_for_testing(ObservingConditionsDriver& driver) {
    return util::http_weather_seams_for_testing(driver, kService);
}

std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(ObservingConditionsDriver& driver) {
    return util::consume_http_weather_link_lost_at_for_testing(driver, kService);
}

}  // namespace alpacacore::vendor::openmeteo
