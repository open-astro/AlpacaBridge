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
#include <alpacacore/safetymonitor_driver.h>

#include <chrono>
#include <functional>
#include <memory>

namespace alpacacore::vendor::conditions {

/// Finds the ObservingConditions device with this device number, or nullptr when none is registered. Looked up on
/// every evaluation, never cached: a device removed or re-added in the web UI is the new one at the next poll.
using ConditionsSource = std::function<std::shared_ptr<ObservingConditionsDriver>(int device_number)>;

/// The clock the hold-off reads (tests pass a fixed one).
using ConditionsClock = std::function<std::chrono::system_clock::time_point()>;

/// The default source: the ObservingConditions devices registered on this bridge (management::DeviceRegistry).
std::shared_ptr<ObservingConditionsDriver> registered_observingconditions(int device_number);

struct ConditionsSafetyConfig {
    int weather_device = 0;  ///< RainRate, WindSpeed, WindGust, Humidity, and CloudCover when the cloud device has none
    int cloud_device = -1;   ///< preferred CloudCover (an allsky camera); -1: none
    double max_cloud_cover = 50.0;  ///< %
    double max_wind_speed = 10.0;   ///< m/s
    double max_wind_gust = 15.0;    ///< m/s
    double max_humidity = 95.0;     ///< %
    std::chrono::seconds hold_off{std::chrono::minutes(15)};
    /// The weather device's newest reading older than this is no reading: unsafe.
    std::chrono::seconds max_weather_age{std::chrono::minutes(30)};
    /// The cloud device's CloudCover older than this is no reading: unsafe.
    std::chrono::seconds max_cloud_age{std::chrono::minutes(15)};
    std::chrono::seconds poll_interval{std::chrono::seconds(30)};
};

/**
 * @brief A rules-based SafetyMonitor over other ObservingConditions devices of this bridge.
 *
 * It measures nothing itself. It reads RainRate, WindSpeed, WindGust and Humidity from the
 * weather device, and CloudCover from the cloud device when that has a value (an allsky
 * camera at night) or from the weather device otherwise. Unsafe at once when a rule fails or
 * a source is missing, disconnected or too old; safe only after every rule has held for the
 * hold-off time. A sensor the source does not report (PropertyNotImplemented, ValueNotSet)
 * has no rule. Connect connects the sources that are not connected; the poll never does, so a
 * source that dropped is unsafe until a client connects it (decision 0009 rule 4). IsSafe
 * throws NotConnected while disconnected.
 */
std::unique_ptr<SafetyMonitorDriver> create_conditions_safetymonitor(int device_number,
                                                                     const ConditionsSafetyConfig& config,
                                                                     ConditionsSource source = {},
                                                                     ConditionsClock clock = {});

}  // namespace alpacacore::vendor::conditions
