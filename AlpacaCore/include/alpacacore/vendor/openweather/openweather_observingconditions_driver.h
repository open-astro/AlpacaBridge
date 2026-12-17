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

#include <alpacacore/observingconditions_driver.h>
#include <alpacacore/util/http_client.h>
#include <alpacacore/util/task_clock.h>

#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <thread>

namespace alpacacore::vendor::openweather {

// The Current Weather endpoint of OpenWeather's free plan. Not a config field: a client-settable URL would carry the
// API key to any host (decision 0007 rule 5).
inline constexpr std::string_view kOpenWeatherCurrentUrl = "https://api.openweathermap.org/data/2.5/weather";

struct OpenWeatherConfig {
    std::string api_key;
    double latitude = 0.0;
    double longitude = 0.0;
    // The free plan allows 1000 calls a day; 600 s is 144.
    std::chrono::seconds poll_interval{std::chrono::seconds(600)};
    std::chrono::milliseconds timeout{std::chrono::milliseconds(5000)};
};

// One reply in Alpaca units. A field the reply does not carry is NaN.
struct OpenWeatherCurrentValues {
    double temperature_c;
    double humidity;
    double dewpoint_c;    // computed from temperature and humidity (Magnus)
    double pressure_hpa;  // main.grnd_level: ASCOM asks for the pressure at the site, not the sea-level value
    double wind_speed_ms;
    double wind_direction_deg;
    double wind_gust_ms;
    double cloud_cover_pct;
    double rain_rate_mmh;     // rain.1h; 0 when the reply has no rain block (OpenWeather omits it while it is dry)
    double observed_epoch_s;  // dt, the observation time; NaN when the reply has none
};

/**
 * @brief Parse an OpenWeather Current Weather reply (units=metric) into Alpaca units.
 *
 * Returns std::nullopt when the reply has no `main` object, the only part every current-weather reply carries.
 */
std::optional<OpenWeatherCurrentValues> parse_openweather_current(std::string_view payload);

/// The request URL for `config`: coordinates with five decimals, metric units, and the key. Keys are hexadecimal; any
/// other character is dropped so nothing but the key reaches the query string.
std::string openweather_request_url(const OpenWeatherConfig& config);

/// Dew point (degrees C) from temperature (degrees C) and relative humidity (%), Magnus formula; NaN when either input
/// is missing or the humidity is not positive.
double openweather_dew_point(double temperature_c, double humidity_pct);

/**
 * @brief Factory function to create the OpenWeather ObservingConditions driver.
 *
 * @param device_number Alpaca device number
 * @param config The key, the site and the poll
 * @param clock The poll's wait, the link-fault stamp and the loss bound (decision 0005; a test seam, the clock must
 *              outlive the driver)
 */
std::unique_ptr<ObservingConditionsDriver> create_openweather_observingconditions(
    int device_number, const OpenWeatherConfig& config, util::TaskClock& clock = util::default_task_clock());

/**
 * @brief As above, but fetching through `http` instead of the libcurl client.
 *
 * A test seam (decision 0015): the production overload delegates here with util::make_curl_http_client(). The driver
 * calls `http` from the connect thread and the poll thread, so it must be thread-safe.
 */
std::unique_ptr<ObservingConditionsDriver> create_openweather_observingconditions(
    int device_number, const OpenWeatherConfig& config, std::shared_ptr<util::HttpClient> http);

/// As above, with the poll, the link-fault stamp and the loss bound on `clock`.
std::unique_ptr<ObservingConditionsDriver> create_openweather_observingconditions(
    int device_number, const OpenWeatherConfig& config, std::shared_ptr<util::HttpClient> http, util::TaskClock& clock);

/// Test seam: replaces the thread factory of the driver's poll slot, so a case can make the poll's start at the end
/// of a Connect fail. Call only while no Connect is in flight. A driver not from the factories above is ignored.
void set_poll_spawn_for_testing(ObservingConditionsDriver& driver,
                                std::function<std::thread(std::function<void()>)> spawn);

/// Test seam: the thread the connection task runs on (AsyncConnectable::set_connection_spawn_for_testing). A spawn
/// that holds the task before it runs lets a case queue a Disconnect against a Connect still in flight. Set it before
/// the first connect or disconnect. `driver` must come from the factories above (std::bad_cast otherwise).
void set_connection_spawn_for_testing(ObservingConditionsDriver& driver,
                                      std::function<std::thread(std::function<void()>)> spawn);

/// Test seam: reads and clears the loss stamp (decision 0009 rule 3); nullopt when no loss was stamped. `driver` must
/// come from the factories above (anything else throws std::bad_cast).
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(ObservingConditionsDriver& driver);

}  // namespace alpacacore::vendor::openweather
