### Fixed
- **Celestron NexStar telescope: the next Connect no longer sends the stop of an `AbortSlew` that ended only a guide pulse** (AlpacaCore, issue #4122). That stop could end a slew that another client started after the disconnect. `AbortSlew` still stops the pulse and checks the stop. Covered with simulated mounts only; not run on a rig.
