### Fixed

- **SVBONY camera: an exposure that failed before its capture start no longer clears an unconfirmed capture stop** (issue #2890). A StartExposure made while an aborted exposure was still returning could fail before it started a capture, and it then marked the capture stop confirmed although the aborted exposure's own stop had failed; the next StartExposure was accepted with the capture possibly still running. It now records a stop result only after a capture start.

### Added (tests)

- **SVBONY camera driver at 100% line coverage** (issue #2890). New cases reach the getters, setter refusals, connect and disconnect failure paths, pulse failures and lost-link paths through the fake SDK, which gains knobs to edit the camera and its control caps, refuse a value read, throw a non-Alpaca exception and answer an empty SDK version; a test seam replaces the pulse slot's thread factory. Dead branches the callers already exclude are removed.
