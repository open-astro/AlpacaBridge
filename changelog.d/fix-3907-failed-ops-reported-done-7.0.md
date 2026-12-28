### Fixed
- **Celestron NexStar and ZWO AM: a pulse that fails no longer moves the reported position** (AlpacaCore, issue #3907): RightAscension and Declination included the whole pulse even when a part of it was never sent (a later part of a long NexStar pulse, a ZWO `:Mg` command that failed, or a ZWO pulse that the driver could not start). They now include only the part that the mount got. On NexStar the pulse also ends at the failure, so `IsPulseGuiding` reads `false` then and not at the end of the full pulse time. `IsPulseGuiding` still gives no error for such a pulse in this release.
- **ZWO AM: a Park sent while Unpark waits for its reply is no longer lost** (AlpacaCore, issue #3907): the Park found the mount still parked and did nothing, or Unpark cleared the state of the new Park, so `AtPark` never became true. Park now waits for the Unpark to end.
- **ZWO AM: a Park of a parked mount clears an earlier motion error** (AlpacaCore, issue #3907): `Slewing` kept the error of an older motion after a Park that had nothing to do.

### Added (tests)
- **NexStar and ZWO AM cases for failed pulses, Park during Unpark and Park at park** (issue #3907): six test cases.
