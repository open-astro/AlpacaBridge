### Fixed
- **OnStep: a reconnect is no longer undone by the lost session** (AlpacaCore, issue #3921): when the mount stopped answering just as a client connected again, the old status poll could declare the new link lost or crash the driver. The old session's threads now end before the reconnect.
- **OnStep: a blocking slew ends with its connection** (AlpacaCore, issue #3921): after a Disconnect and a new Connect, a SlewToCoordinates, SlewToTarget or SlewToAltAz still waiting from before reported success. It now fails with NotConnected.

### Added (tests)
- **Shared mount scenario for a blocking slew across a Disconnect and Connect** (issue #3921): every mount with a sequence test runs it.
