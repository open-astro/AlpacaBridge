---
applyTo: "AlpacaCore/src/vendors/openweather/**,AlpacaCore/include/alpacacore/vendor/openweather/**,AlpacaCore/tests/*openweather*,AlpacaCore/conformu/OpenWeather/**"
---

### OpenWeather

Devices: ObservingConditions (issue #3195).

No SDK: reads OpenWeather's Current Weather API (`https://api.openweathermap.org/data/2.5/weather`, units metric)
for a configured latitude and longitude. Temperature, humidity, pressure, wind speed, direction and gust, cloud cover
and rain rate come from the reply; DewPoint is computed from temperature and humidity (Magnus, Sonntag constants).

#### The API key (issue #3195)

- `apiKey` is a `Role::Secret` field ([decision 0004](../../docs/decisions/0004-device-catalog.md) rule 5): AlpacaHTTP
  keeps it in `config/secrets.json` (mode 0600, by device type, number and unique ID), never in
  `registered_devices.json`, and no response returns it. The web form shows it as set or not set, and an empty box
  keeps the stored key. Removing the device deletes the key; the web UI's edit keeps it (`configuredevice` `replaces`; `removedevice` `keepSecrets` for a client that
  removes and adds again).
- The address is a constant (`kOpenWeatherCurrentUrl`), not a config field: a client-settable host would let any host
  on the LAN receive the key ([decision 0007](../../docs/decisions/0007-lan-surface-threat-model.md) rule 5).
- No text names the request URL, which carries the key in its `appid=` query: not a log line, not an exception, not
  `LastConnectError` (decision 0007 rule 8). The `util::HttpClient` errors carry libcurl's error text, never the URL.
  OpenWeather's 401 and 429 get their own messages (a refused key, the call limit); any other status of 400 or more is
  named by its number.
- `openweather_request_url()` keeps only the alphanumeric characters of the key, so nothing else reaches the query.

#### Units and sensors

- **Pressure** is `main.grnd_level`, the pressure at ground level at the location: ASCOM asks for the pressure at the
  observatory, not reduced to sea level, which is what `main.pressure` is. A reply with no `grnd_level` leaves Pressure
  unset.
- **RainRate** is rain plus snow (issue #3916): `rain.1h` + `snow.1h`, which OpenWeather documents as precipitation in
  mm/h. A block with only a 3 h total (not in today's documentation) counts as that total divided by 3. OpenWeather
  leaves a block out while there is none, so no block reads 0. A block with no number leaves the rate unset, unless
  the other block is above 0. OpenWeather does not say whether a snow figure is melted water or depth, so while it
  snows the number shows that something falls, not how much water.
- **WindDirection** is 0 while the wind speed is 0, as ASCOM asks (issue #3922).
- **CloudCover** is the model's `clouds.all`, not a measurement at the site.
- OpenWeather omits a value it has none for (`wind.gust` on a calm day). A sensor is supported from its first value and
  stays supported (the WeeWX rule): `PropertyNotImplemented` before, `ValueNotSet` when a later reply leaves it out.
- SkyBrightness, SkyQuality, SkyTemperature and StarFWHM are `PropertyNotImplemented`.

#### Shared driver

The poll, the fault latch, the link loss and the served snapshot are `util::make_http_weather_driver()`
(`AlpacaCore/src/core/util/http_weather_driver.cpp`), shared with Open-Meteo. This vendor's file holds the request, the
parser and the sensor list. The sections below hold for both.

#### Link loss (decision 0009)

The OpenWeather Adoption row of [decision 0009](../../docs/adoption/0009-link-loss-and-relink-policy.md) is the WeeWX
policy with the same two deltas:

- **No HTTP failure is a loss by itself.** No reply, a status of 400 or more and a reply that is not current weather
  each count as one failed poll fetch for `util::PolledLinkHealth`; three in a row latch the fault (sensor reads and
  `TimeSinceLastUpdate` throw `DriverException` with the fault text, `Connected` stays true). A failed `Refresh` reports
  its own error and does not count; a good one clears the fault.
- **The staleness bound is `max(util::kLinkStalenessBound, 2 x poll_interval)`**, from the latch stamp on the task
  clock. With the default 600 s poll the feed latches at the third failed poll and is lost at the fifth: `Connected`
  false, every member but `SensorDescription` `NotConnected`, the poll ends and the cached snapshot and sensor times are
  dropped. Only the client's Connect relinks.

Unlike WeeWX, the poll waits one interval before its first fetch: the Connect has just fetched, and a second call at
once spends the free plan's budget (1000 calls a day) for nothing.

#### Observation time

`TimeSinceLastUpdate` counts from the reply's `dt`, OpenWeather's observation time. The fetch time stands in when the
reply has no usable `dt`, or one ahead of the bridge clock by up to 60 s (the WeeWX rule, issue #3025): the comparison
runs on the parsed number, so no epoch can overflow and the age is never negative. An unchanged `dt` more than 60 s
ahead ages on the task clock from the first fetch that saw it (issue #4327): `util::ObservationAge` holds the rule, and
the [WeeWX file](weewx.instructions.md#observation-time-issues-3025-and-4327) states it in full.

#### Served state

Every sensor getter and `TimeSinceLastUpdate` serve the last committed reply under the driver's
leaf `data_mutex_` and never fetch (decision 0016). A frame is never refused for its age alone: its age is what
`TimeSinceLastUpdate` reports. While the fault is latched the getters refuse with `DriverException`; once the feed is
lost they throw `NotConnected`. A reply is dropped when the served one comes from a fetch that started later, so a slow
`Refresh` never overwrites a newer poll (issue #3922).

`SensorDescription` answers while disconnected (issue #3922), as WeeWX: a sensor OpenWeather has reported since the
driver started keeps its description, one it has not reported is `NotConnected`, and SkyBrightness, SkyQuality,
SkyTemperature and StarFWHM are `PropertyNotImplemented`.

#### Tests

`test_openweather_observingconditions.cpp` runs the poll on `FakeTaskClock` over `FakeHttpClient`; the stress cases in
`test_openweather_concurrency_stress.cpp` run behind `LockedHttpClient`. The fake ConformU row
(`scripts/conformu_fake_runs.tsv`) runs the driver over `FakeHttpClient` with a scripted reply of all nine sensors; it
is fake evidence only. The secret storage is tested in AlpacaHTTP (`test_secret_store.cpp`, and the no-leak case in
`test_router_management.cpp`).
