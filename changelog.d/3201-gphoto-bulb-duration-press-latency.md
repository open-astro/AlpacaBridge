### Fixed
- **GPhoto bulb `LastExposureDuration` no longer counts the shutter-open command time** (AlpacaCore, issue #3201): the hold is timed from when the open command (Canon `eosremoterelease` press, or the bulb toggle) returns, so a 2 s bulb frame on a Canon EOS 70D reports about 2.0 s instead of 2.09 s. Mirror lock-up bulb frames are timed the same way.
