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

#include <alpacacore/util/error_handling.h>
#include <alpacacore/vendor/openweather/openweather_observingconditions_driver.h>

#include <chrono>

#include "../../catalog/builtin_descriptors.h"
#include "openweather_fields.h"

namespace alpacacore::catalog {

// The ranges are the schema's: normalize() has refused an API config out of range, and turned a persisted one into
// the default, before create runs.
void register_openweather_factory(DeviceCatalog& catalog) {
    Factory factory;
    factory.key = DeviceKey{"openweather", DeviceType::ObservingConditions};
    factory.create = [](const DeviceConfig& config, int device_number) {
        vendor::openweather::OpenWeatherConfig openweather_config;
        openweather_config.api_key = config.get(kOpenWeatherApiKey);
        if (openweather_config.api_key.empty()) {
            throw AlpacaException("OpenWeather observing conditions requires apiKey", AlpacaError::InvalidValue);
        }
        openweather_config.latitude = config.get(kOpenWeatherLatitude);
        openweather_config.longitude = config.get(kOpenWeatherLongitude);
        openweather_config.poll_interval = std::chrono::seconds(config.get(kOpenWeatherPollIntervalSeconds));
        openweather_config.timeout = std::chrono::milliseconds(config.get(kOpenWeatherTimeoutMs));
        return vendor::openweather::create_openweather_observingconditions(device_number, openweather_config);
    };
    catalog.add(std::move(factory));
}

}  // namespace alpacacore::catalog
