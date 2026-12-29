### Fixed
- **iOptron: an AbortSlew that cannot be sent keeps the time limit of the slew** (AlpacaCore, issue #3921): AbortSlew ended the time limit of a running GOTO, Park or FindHome, and cleared a stored `Slewing` error, before its stop went out. When the stop could not be sent, AbortSlew raised an error, but the mount moved on with no limit. The driver also no longer sent an earlier stop again that the mount had ignored. The limit, the error and the check of the earlier stop now end only when the new stop was sent. Tested with a simulated mount, not on hardware.

### Added (tests)
- **iOptron AbortSlew with a stop that cannot be sent** (issue #3921): three cases, for the time limit, the stored error and the check of an earlier stop.
