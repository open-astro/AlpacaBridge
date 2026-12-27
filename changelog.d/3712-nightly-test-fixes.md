### Fixed (tests)

- **Three tests no longer fail or stop the nightly build for no reason** (AlpacaCore, issues #3712 and #3715). The Celestron blocking slew tests wait for the slew, not for the paused status poll. The WandererAstro filter wheel test lets a slow reader catch up before it moves the clock. The ZWO dew heater tests build again in an optimized build.
