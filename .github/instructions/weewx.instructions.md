---
applyTo: "AlpacaCore/src/vendors/weewx/**,AlpacaCore/include/alpacacore/vendor/weewx/**,AlpacaCore/tests/*weewx*,AlpacaCore/conformu/WeeWX/**"
---

### WeeWX

Devices: ObservingConditions.

No external SDK — reads weather data from a local WeeWX weather station instance.

#### Link loss (decision 0009, issue #1984)

The feed is HTTP polled every `poll_interval` (900 s by default), so the shared link-health rules apply with two
WeeWX deltas ([decision 0009](../../docs/decisions/0009-link-loss-and-relink-policy.md), WeeWX Adoption row):

- **No HTTP failure is a loss by itself.** A libcurl error (refused, dropped or timed-out connection), a status of 400
  or more and a body that does not parse each count as one failed poll fetch for `util::PolledLinkHealth`: a web
  server restart is fixed by the next poll. Three in a row latch the fault (sensor reads and `TimeSinceLastUpdate`
  throw `DriverException` with the fault text, `Connected` stays true). Only the poll counts: a failed `Refresh`
  reports its own error, a good one clears the fault.
- **The staleness bound is `max(util::kLinkStalenessBound, 2 x poll_interval)`**, from the latch stamp on the task
  clock, checked after each failed poll. The 30 s default would lose a 15-minute feed at its first poll after the
  latch. With the default interval the feed latches at the third failed poll and is lost at the fifth: `Connected`
  false, every member but `SensorDescription` `NotConnected`, the poll ends and the cached snapshot is dropped. Only the
  client's Connect relinks; `get_link_fault()` keeps the fault text until the next Connect or Disconnect.

**`SensorDescription` while disconnected** (#3922): a sensor the feed has reported since the driver started keeps its
description. One the feed has not reported is `NotConnected`, because only a Connect can find it. One WeeWX never serves
(CloudCover, RainRate, SkyBrightness, StarFWHM, WindDirection, WindGust) is `PropertyNotImplemented`.

`weewxUrl` is a `Role::Url` field, so the API refuses a scheme other than http and https, or more than 8192 bytes,
and a client sees its password masked (http-integration instructions).

The feed is fetched through `util::HttpClient` (decision 0023, issue #1753); no WeeWX file names libcurl. The seam
holds the body cap, the `http`/`https` allow-list and the call timeout, tested in `test_http_client.cpp`.

Tests run the poll on `FakeTaskClock` (`test_weewx_observingconditions.cpp`, with `FakeHttpClient` or the loopback
`LoopbackHttpServer`, which the production factory's libcurl client reaches through its trailing clock argument); the
staleness loss under contention is a `[stress]` case in `test_weewx_concurrency_stress.cpp`, over `FakeHttpClient`
behind `LockedHttpClient`.

The fake ConformU row (`scripts/conformu_fake_runs.tsv`, #2697) runs the driver over `FakeHttpClient` with a scripted
feed of all seven sensors (`conformu_observingconditions_factories.h`), with the poll on the real task clock; it is
fake evidence only.

#### Units and Pressure (issue #3916)

The feed is `lcd_datasheet.current`: one object per sensor, `{"value": n, "units": "label"}`. This is the shape of the
weewx-json extension's template, which writes `units` beside every value: the label WeeWX prints for the unit the
report is set to. A station can report in US, METRIC or METRICWX units, or mix them, so the label decides per sensor.

- `outTemp`, `dewpoint`, `sqmTemp`: °F, °C, K. `wind_speed`: mph, km/h, m/s, knots. `pressure`: inHg, mbar, hPa, kPa,
  mmHg. WeeWX's unit names (`degree_C`, `km_per_hour`) and the common short forms count too. The degree sign may be
  UTF-8, a JSON escape, an HTML entity or missing (WeeWX's `strict_ascii`). A new label goes in the unit tables of
  `weewx_observingconditions_driver.cpp`.
- **A missing or unknown label is refused, never guessed.** The sensor's getter raises `DriverException` with the
  reason; the other sensors keep answering. It is not `ValueNotSet` or `PropertyNotImplemented`: the conditions safety
  monitor has no rule for a sensor that answers those, so a refused wind would pass as safe.
- `outHumidity` is a percentage in every WeeWX unit system, so only its label may be missing. `sqm` is in mag/arcsec²
  and WeeWX has no unit for it: its label is not read.
- **Pressure** is `pressure`, the pressure at the station. `barometer` is reduced to sea level and ASCOM wants the
  pressure at the site, so a feed with only `barometer` has no Pressure (`PropertyNotImplemented`).

#### Order of the fetches (issue #3922)

Each fetch takes a serial when it starts. A reply is dropped when the served one comes from a later fetch, so a slow
`Refresh` never puts an older reading over a newer poll's and never clears a fault latched since.

#### Observation time (issues #3025 and #4327)

`TimeSinceLastUpdate` counts from the observation time the feed reports: `current.dateTime`, then the datasheet's
`dateTime`, then `generation_time` (a value above 1e12 is read as milliseconds). The fetch time stands in when the feed
carries none of them, when the one it carries is ahead of the bridge clock by up to 60 s, or when it does not fit
`system_clock` (above about 9.2e9 s on libstdc++: a broken feed). The check runs on the parsed number, with no
`time_point` conversion, so no epoch can overflow and the age is never negative from a feed timestamp.

An observation time more than 60 s ahead means that the bridge clock or the station clock is wrong. A station that
stopped serves that same time at every fetch, so the fetch time would make it read fresh for ever (issue #4327). Its age
counts on the task clock from the first fetch that saw it: a fetch of the unchanged time does not reset the age, nor
does a reconnect or a step of the bridge clock. A changed time starts a new age. Once the bridge clock has passed the
time, the larger of the two ages counts, so a clock that NTP set right gives the true age at once. The first fetch
after a start still reads fresh. `util::ObservationAge` (`util/observation_age.h`) holds the rule, for OpenWeather and
Open-Meteo too. An observation time behind the bridge clock is taken as it is: while that clock is behind, the age then
reads too small by the same amount, and the driver cannot see it.

Every key is read only as a member of its own object (a `"key"` followed by `:`, never a string that spells it nor a
key of a nested object): `lcd_datasheet` and `generation_time` of the top-level object, `current` and the fallback
`dateTime` of `lcd_datasheet`, each sensor and the first `dateTime` of `current`. A sensor or epoch is the `"value"`
member of that key's own object, and for an epoch also a bare number right after its colon. A key holding `null`, a
bare number (a sensor), a string or an object with no `"value"` is unset, and nothing is read from a following field
(#3483: a bare `dateTime` before the sensors read the next sensor's value as the time, an age of about 57 years).
