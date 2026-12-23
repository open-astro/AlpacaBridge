### Added (tests)

- **Fuzz targets for the Jackery, Celestron, WeeWX and OpenWeather parsers** (AlpacaCore, AlpacaHTTP, issue #3545): four new libFuzzer targets read Jackery Explorer Bluetooth LE adverts and notifications, Celestron AUX frames and NexStar handset replies, the WeeWX feed and OpenWeather replies. The Jackery and Celestron targets also build frames with a valid checksum from the input, so the fuzzer reaches the checks after it. The nightly run fuzzes each target for five minutes, and CI replays the checked-in corpora. No parser behaviour changes.
