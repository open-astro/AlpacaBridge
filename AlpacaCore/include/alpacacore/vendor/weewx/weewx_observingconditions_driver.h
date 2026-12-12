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

namespace alpacacore::vendor::weewx {

struct WeeWxHttpConfig {
    std::string url;
    std::chrono::seconds poll_interval{std::chrono::seconds(900)};
    std::chrono::milliseconds timeout{std::chrono::milliseconds(5000)};
};

struct WeeWxCurrentValues {
    double temperature_c;
    double humidity;
    double dewpoint_c;
    double wind_speed_ms;
    double pressure_hpa;
    double sky_quality;
    double sky_temperature_c;
};

/**
 * @brief Parse the WeeWX current JSON payload into Alpaca ObservingConditions units.
 *
 * This parser is intentionally tolerant of invalid JSON outside the current block.
 * Returns std::nullopt if the current block cannot be located.
 */
std::optional<WeeWxCurrentValues> parse_weewx_current(std::string_view payload);

/**
 * @brief Factory function to create WeeWX ObservingConditions driver.
 *
 * @param device_number Alpaca device number
 * @param config HTTP configuration for WeeWX JSON feed
 * @param clock The poll's wait, the link-fault stamp and the loss bound (decision 0005; a test seam, the
 *              clock must outlive the driver)
 * @return Unique pointer to observing conditions driver
 */
std::unique_ptr<ObservingConditionsDriver> create_weewx_observingconditions(
    int device_number, const WeeWxHttpConfig& config, util::TaskClock& clock = util::default_task_clock());

/**
 * @brief As above, but fetching the feed through `http` instead of the libcurl client.
 *
 * A test seam (decision 0015): the production overload delegates here with util::make_curl_http_client(). The
 * driver calls `http` from the connect thread and the poll thread, so it must be thread-safe.
 */
std::unique_ptr<ObservingConditionsDriver> create_weewx_observingconditions(int device_number,
                                                                            const WeeWxHttpConfig& config,
                                                                            std::shared_ptr<util::HttpClient> http);

/**
 * @brief As above, with the poll, the link-fault stamp and the loss bound on `clock` (a test seam; the clock must
 *        outlive the driver).
 */
std::unique_ptr<ObservingConditionsDriver> create_weewx_observingconditions(int device_number,
                                                                            const WeeWxHttpConfig& config,
                                                                            std::shared_ptr<util::HttpClient> http,
                                                                            util::TaskClock& clock);

/// Test seam: replaces the thread factory of the driver's poll slot, so a case can make the poll's start at the end
/// of a Connect fail. Call only while no Connect is in flight. A driver not from the factories above is ignored.
void set_poll_spawn_for_testing(ObservingConditionsDriver& driver,
                                std::function<std::thread(std::function<void()>)> spawn);

/// Test seam: the thread the connection task runs on (AsyncConnectable::set_connection_spawn_for_testing). A spawn
/// that holds the task before it runs lets a case queue a Disconnect against a Connect still in flight. Set it before
/// the first connect or disconnect. `driver` must come from the factories above (std::bad_cast otherwise).
void set_connection_spawn_for_testing(ObservingConditionsDriver& driver,
                                      std::function<std::thread(std::function<void()>)> spawn);

/// Test seam (#3025): the observation time the driver stamps a reading of `payload` with, when the bridge's clock
/// reads `fetched` at the fetch. Throws AlpacaException as a Connect does when the payload has no current block.
std::chrono::system_clock::time_point parse_weewx_timestamp_for_testing(std::string_view payload,
                                                                        std::chrono::system_clock::time_point fetched);

/// Test seam: reads and clears the loss stamp (decision 0009 rule 3); nullopt when no loss was stamped. `driver` must
/// come from the factories above (anything else throws std::bad_cast).
std::optional<util::TaskClock::clock::time_point> consume_link_lost_at_for_testing(ObservingConditionsDriver& driver);

} // namespace alpacacore::vendor::weewx
