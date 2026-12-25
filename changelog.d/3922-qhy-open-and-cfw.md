### Fixed

- **QHY: connecting one camera no longer stops another QHY camera** (AlpacaCore, issue #3922). While one camera connected or disconnected, or while the driver looked for cameras, `AbortExposure` and every other call to a second QHY camera waited until that was finished. The second camera now continues to work. Not tested on hardware with two cameras.
