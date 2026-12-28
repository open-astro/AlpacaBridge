### Fixed
- **Read-only thermal switches now return the ASCOM error code** (AlpacaCore, issue #4181). The ZWO dew heater and Player One heater and fan return `NotImplemented` (0x400) for `SetSwitch` and `SetSwitchValue` when `CanWrite` is false.
