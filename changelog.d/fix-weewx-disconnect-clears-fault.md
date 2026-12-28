### Fixed
- **WeeWX and OpenWeather: a Disconnect during a reconnect clears the kept link fault** (AlpacaCore, issue #3416): after a lost feed, a Disconnect sent while a Connect was still starting stopped that Connect but left the old fault text in the management listing. Decision 0009 says the text lasts only until the next Connect or Disconnect, and now it does for both weather drivers.

### Added (tests)
- **Recorded-Disconnect fault cases** (issue #3416): one case each for WeeWX and OpenWeather, and the same case for the sibling drivers whose fault is already cleared there (the WandererAstro cover, filter wheel, box and rotator, the Gemini PDH and both Gemini flat panel drivers), with a connection-spawn test seam added to each of those drivers. The last `skipped-gap` entry in the WeeWX mutation baseline is now classified `equivalent`, and the baseline's line anchors follow the current source.
