### Added

- **Open-Meteo observing conditions** (AlpacaCore and AlpacaHTTP, vendor `openmeteo`): temperature, humidity, dew point, ground-level pressure, wind, gust, cloud cover and rain rate for a configured site from Open-Meteo's free weather API, with no key. The values come from weather models.

### Changed

- **One driver for polled weather services** (AlpacaCore, vendor `openweather`): the poll, fault and link-loss code of the OpenWeather driver moved to `util::make_http_weather_driver()`, which Open-Meteo shares. OpenWeather behaves as before.
