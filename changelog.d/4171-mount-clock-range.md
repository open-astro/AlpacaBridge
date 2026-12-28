### Breaking changes
- **Mount clock writes now reject dates outside the supported range** (AlpacaCore, issue #4171). **After upgrading: set UTCDate to a year from 2000 through 2099 for OnStep (UTC), SynScan and NexStar (host local time), or 2000 through 2079 for ZWO AM (UTC). For iOptron, use 2000-01-01T12:00:00Z or later.**

### Fixed
- **Mount drivers prevent century errors and negative time commands** (AlpacaCore, issue #4171). An invalid UTCDate returns InvalidValue before the driver checks the connection, changes the stored time or sends a command. See Breaking changes for the date limits.
