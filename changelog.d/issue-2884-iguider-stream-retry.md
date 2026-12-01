### Added (tests)
- **iOptron iGuider frame read recovery** (AlpacaCore, issue #2884). Check that failed reads restart the stream on the retry timer, preserve the open camera and clear the fault when a frame arrives.
- **iOptron iFR serial loss** (AlpacaCore, issue #2884). Check for a lost link when the unit is unplugged after receiving a command but before replying.
