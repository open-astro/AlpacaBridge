### Fixed
- **Canon and Nikon cameras: the shutter is closed when the command that opens it fails** (AlpacaCore, issue #3922): in a bulb exposure, and with mirror lock-up on, the camera can open the shutter and the reply can then be lost. The driver reported the failed exposure but sent no close, so the shutter could stay open until the user acted on the camera. It now sends the close command first. The exposure still fails with the same error. If the close fails too, the log has a warning. Tested with a simulated camera only, not on hardware.

### Added (tests)
- **Failed shutter open** (issue #3922): one case for the Nikon bulb command, the Canon press, both presses of mirror lock-up, and a close that also fails.

### Fixed (tests)
- **The GPhoto case for AbortExposure after StopExposure waits for the end of the exposure** (issue #3922): it read the shutter commands while the driver could still send the close, so it failed at random.
