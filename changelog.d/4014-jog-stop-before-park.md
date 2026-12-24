### Fixed
- **SynScan and Celestron NexStar telescopes: a Park or a slew now stops the axis that a MoveAxis moves before its own GOTO** (AlpacaCore, issue #4014). A Disconnect right after a Park (on NexStar also after SlewToCoordinatesAsync) could close the link while that axis still moved, with nothing left to stop it: the driver had already dropped its record of the MoveAxis and its time limit. Now both stay until the mount has taken the stop. A Disconnect in between stops the axis, and a Park or slew that cannot start leaves the MoveAxis its time limit. If the stop fails, no GOTO goes out and Slewing reports the failure. On NexStar a blocking slew and FindHome do the same. Covered with simulated mounts only; not run on a rig.

### Added (tests)
- **Shared mount scenarios for a Disconnect right after a Park or a SlewToCoordinatesAsync over a MoveAxis** (issue #4014), run for every mount with a sequence test.
