### Fixed
- **iOptron iFR rotator: a move during a Sync no longer turns to the mirrored angle** (AlpacaCore, issue #3913): with Reverse on, the driver makes a Sync in three steps, and the unit is not reversed between them. A move or a Reverse change from another client in that time went out between the steps, so the rotator turned to the mirrored angle. A move or a Reverse change now waits until the Sync has ended. Tested with a simulated unit, not on hardware.
- **iOptron iFR: a Halt goes out before any waiting command, and a move it overtakes is not sent** (AlpacaCore, issue #3913): a Halt of the rotator or the focuser could wait while the driver sent more commands, and a rotator move that was still waiting was sent after the Halt, so the rotator turned after it was stopped. The Halt is now the next command. A rotator move that a Halt or a Disconnect overtakes before it was sent now fails and is not sent. Tested with a simulated unit, not on hardware.
- **iOptron iFR focuser: a move that a Halt or a Disconnect overtakes is not sent** (AlpacaCore, issue #3922): a move that was still waiting when a Halt or a Disconnect came was sent after the stop, so the focuser moved after it was stopped. That move now fails and is not sent. Tested with a simulated unit, not on hardware.

### Added (tests)
- **iFR rotator overlap cases** (issue #3913): a move and a Reverse change during a reversed Sync, and a Halt or a Disconnect that overtakes a move.
- **iFR focuser halt case** (issue #3922): a Halt, a Disconnect, and a Disconnect with a new Connect while a move waits.
