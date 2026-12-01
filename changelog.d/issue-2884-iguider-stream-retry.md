### Added (tests)
- **iOptron iGuider frame read recovery** (AlpacaCore, issue #2884). Check that failed reads restart the stream on the retry timer, preserve the open camera and clear the fault when a frame arrives.
