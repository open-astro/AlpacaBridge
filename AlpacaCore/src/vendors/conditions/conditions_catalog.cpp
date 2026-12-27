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

// The conditions safety monitor factory, compiled only under ALPACACORE_ENABLE_CONDITIONS.

#include <alpacacore/vendor/conditions/conditions_safetymonitor_driver.h>

#include "../../catalog/builtin_descriptors.h"
#include "conditions_fields.h"

namespace alpacacore::catalog {

void register_conditions_factory(DeviceCatalog& catalog) {
    Factory safety;
    safety.key = DeviceKey{"conditions", DeviceType::SafetyMonitor};
    safety.create = [](const DeviceConfig& config, int device_number) -> std::unique_ptr<AlpacaDriver> {
        vendor::conditions::ConditionsSafetyConfig cfg;
        cfg.weather_device = static_cast<int>(config.get(kConditionsWeatherDevice));
        cfg.cloud_device = static_cast<int>(config.get(kConditionsCloudDevice));
        cfg.max_cloud_cover = config.get(kConditionsMaxCloudCover);
        cfg.max_wind_speed = config.get(kConditionsMaxWindSpeed);
        cfg.max_wind_gust = config.get(kConditionsMaxWindGust);
        cfg.max_humidity = config.get(kConditionsMaxHumidity);
        cfg.hold_off = std::chrono::minutes(config.get(kConditionsHoldOffMinutes));
        cfg.max_weather_age = std::chrono::minutes(config.get(kConditionsMaxWeatherAgeMinutes));
        cfg.max_cloud_age = std::chrono::minutes(config.get(kConditionsMaxCloudAgeMinutes));
        cfg.poll_interval = std::chrono::seconds(config.get(kConditionsPollIntervalSeconds));
        return vendor::conditions::create_conditions_safetymonitor(device_number, cfg);
    };
    catalog.add(std::move(safety));
}

}  // namespace alpacacore::catalog
