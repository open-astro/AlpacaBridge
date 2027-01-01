---
applyTo: "AlpacaCore/src/vendors/openmeteo/**,AlpacaCore/include/alpacacore/vendor/openmeteo/**,AlpacaCore/tests/*openmeteo*,AlpacaCore/conformu/OpenMeteo/**"
---

### Open-Meteo

Devices: ObservingConditions.

No SDK and no key: reads the `current` block of Open-Meteo's free forecast API (`https://api.open-meteo.com/v1/forecast`)
for a configured latitude and longitude. The poll, the fault latch, the link loss and the served snapshot are
`util::make_http_weather_driver()`, shared with OpenWeather; the
[OpenWeather instructions](openweather.instructions.md) describe them. This vendor holds only the request, the parser
and the sensor list.

- The values are weather-model output for the site, not measurements. `time` is the model step they are for (every
  `interval` seconds, 900 today), and `TimeSinceLastUpdate` counts from it
  ([WeeWX's rule](weewx.instructions.md#observation-time-issues-3025-and-4327) for a time ahead of the bridge clock).
- **Pressure** is `surface_pressure`, the pressure at the site's ground level, never `pressure_msl`.
- **RainRate** is `precipitation` (rain, showers and snow as water, summed over the last `interval`) scaled to mm/h. A
  reply with no `interval` leaves it unset.
- **WindDirection** is 0 while the wind speed is 0, as ASCOM asks (issue #3922). The request asks for m/s.
- SkyBrightness, SkyQuality, SkyTemperature and StarFWHM are `PropertyNotImplemented`.
- The address is a constant, not a config field. The free API is for non-commercial use and its data is CC BY 4.0: keep
  the credit and the link to Open-Meteo.com in the web form.
- The poll is 600 s by default (144 calls a day; the free limit is 10,000).
- The fake ConformU row (`scripts/conformu_fake_runs.tsv`) runs the driver over `FakeHttpClient` with a scripted reply of
  all nine sensors; it is fake evidence only.
