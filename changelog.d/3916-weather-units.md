### Breaking changes
- **WeeWX: Pressure is no longer the sea-level value** (WeeWX ObservingConditions, issue #3916): a feed that carries only `barometer` now answers Pressure with not implemented. The driver used to serve `barometer`, which WeeWX reduces to sea level; ASCOM asks for the pressure at the site. **After upgrading:** if you use Pressure, add WeeWX's `pressure` value, with its units, to `lcd_datasheet.current` in the feed.
- **WeeWX: a temperature, dew point, sky temperature, wind speed or pressure without a known unit is an error** (WeeWX ObservingConditions, issue #3916): the driver used to read every number as US units. A feed that leaves out `units`, or names a unit the driver does not know, now gets an error for that sensor only, and a Conditions safety monitor that uses its wind speed reads unsafe. **After upgrading:** make sure each of these values in the feed has its `units` (for example `°C`, `km/h`, `mbar`).

### Fixed
- **WeeWX: metric stations read correctly** (WeeWX ObservingConditions, issue #3916). The driver ignored the `units` in the feed and converted every value from US units, so 15 °C read -9.4 and 12 m/s of wind read 5.4, which could pass a wind limit. It now converts from the unit each value names: °F, °C or K; mph, km/h, m/s or knots; inHg, mbar, hPa, kPa or mmHg. For feeds with no units and for Pressure, see Breaking changes.
- **OpenWeather: RainRate counts snow** (OpenWeather ObservingConditions, issue #3916). It read 0 while it snowed, so the rain rule of a Conditions safety monitor did not trip. The rate is now rain plus snow, and a reply with only a 3-hour total counts too.
- **OpenWeather: WindDirection is 0 in calm air** (OpenWeather ObservingConditions, issue #3922), as ASCOM asks.
- **WeeWX and OpenWeather: a slow Refresh no longer overwrites a newer reading** (issue #3922), and no longer clears a feed fault found while it was waiting.

### Added (tests)
- **OpenWeather config round-trip through the HTTP API** (AlpacaHTTP, issue #3916): every setting survives, and the API key is shown only as set.
