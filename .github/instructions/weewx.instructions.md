---
applyTo: "AlpacaCore/src/vendors/weewx/**,AlpacaCore/include/alpacacore/vendor/weewx/**,AlpacaCore/tests/*weewx*,AlpacaCore/conformu/WeeWX/**"
---

### WeeWX

Devices: ObservingConditions.

No external SDK — reads weather data from a local WeeWX weather station instance.

#### Observation time (issue #3025)

`TimeSinceLastUpdate` counts from the observation time the feed reports: `current.dateTime`, then the datasheet's
`dateTime`, then `generation_time` (a value above 1e12 is read as milliseconds). The fetch time stands in when the feed
carries none of them, or when the one it carries is ahead of the bridge clock: a skewed station clock or a broken feed,
including an epoch too large for `system_clock` (about 9.2e9 s on libstdc++). The check runs on the parsed number,
before any `time_point` conversion, so no epoch can overflow and the age is never negative from a feed timestamp.
