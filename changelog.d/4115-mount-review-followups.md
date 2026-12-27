### Fixed
- **ZWO AM: a PulseGuide with a duration of zero is refused on an axis that a MoveAxis moves** (AlpacaCore, issue #4115): the driver accepted it and sent nothing. It now gives `InvalidOperation`, as for any other duration on that axis and as the Bisque driver does.

### Added (tests)
- **Mount stops and pulses** (AlpacaCore tests, issue #4115): SynScan keeps the stop of a newer AbortSlew owed when an older check verifies its own stop; the ZWO AM wrapper tells a `:MS` that was not written from one with no answer; a Bisque PulseGuide that waits for a stop check fails when a settle time starts; iOptron refuses a PulseGuide until a poll has ended a GOTO that missed its target.
