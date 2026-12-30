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
#include <alpacacore/util/http_weather_driver.h>
#include <alpacacore/util/task_clock.h>

#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <string_view>

namespace alpacacore::vendor::openmeteo {

// The forecast endpoint of Open-Meteo's free, key-less API (non-commercial use, data under CC BY 4.0). Not a config
// field: a client-settable URL would let any host on the LAN choose where the bridge connects.
inline constexpr std::string_view kOpenMeteoForecastUrl = "https://api.open-meteo.com/v1/forecast";

struct OpenMeteoConfig {
    double latitude = 0.0;
    double longitude = 0.0;
    std::chrono::seconds poll_interval{std::chrono::seconds(600)};
    std::chrono::milliseconds timeout{std::chrono::milliseconds(5000)};
};

/**
 * @brief Parse a forecast reply with a `current` block (wind in m/s, unix times) into Alpaca units.
 *
 * The precipitation is the sum over the block's `interval`, so the rain rate is that sum per hour; without an interval
 * it is unset. Returns std::nullopt when the reply has no `current` object.
 */
std::optional<util::WeatherReading> parse_openmeteo_current(std::string_view payload);

/// The request URL for `config`: coordinates with five decimals and the nine values the driver serves.
std::string openmeteo_request_url(const OpenMeteoConfig& config);

/**
 * @brief Factory function to create the Open-Meteo ObservingConditions driver.
 *
 * @param device_number Alpaca device number
 * @param config The site and the poll
 * @param clock The poll's wait, the link-fault stamp and the loss bound (decision 0005; a test seam, the clock must
 *              outlive the driver)
 */
std::unique_ptr<ObservingConditionsDriver> create_openmeteo_observingconditions(
    int device_number, const OpenMeteoConfig& config, util::TaskClock& clock = util::default_task_clock());

/// As above, but fetching through `http` instead of the libcurl client: a test seam (decision 0015). `http` must be
/// thread-safe.
std::unique_ptr<ObservingConditionsDriver> create_openmeteo_observingconditions(
    int device_number, const OpenMeteoConfig& config, std::shared_ptr<util::HttpClient> http,
    util::TaskClock& clock = util::default_task_clock());

/// The seams of a driver from the factories above. Throws std::bad_cast on any other driver.
util::HttpWeatherSeams& seams_for_testing(ObservingConditionsDriver& driver);

/// Test seam: reads and clears the loss stamp (decision 0009 rule 3); nullopt when no loss was stamped.
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(ObservingConditionsDriver& driver);

}  // namespace alpacacore::vendor::openmeteo
