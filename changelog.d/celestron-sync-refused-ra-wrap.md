### Fixed (tests)

- **A Celestron Sync test no longer fails for half an hour each day** (AlpacaCore tests): "SyncToCoordinates is refused while a slew is in progress" added 0.5 h to a right ascension that follows the sidereal time. For about 30 minutes each day the sum was 24 h or more, so the driver refused the value itself (InvalidValue) before it looked at the slew (InvalidOperation). The test now wraps the sum at 24 h.
