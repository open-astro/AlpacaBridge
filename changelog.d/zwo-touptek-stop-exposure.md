### Fixed

- **ZWO cameras: StopExposure returns the frame** (AlpacaCore, issue #4188): `StopExposure` threw the frame away as `AbortExposure` does, although `CanStopExposure` reads true. The driver now ends the exposure, reads the frame out and reports the time exposed as `LastExposureDuration`. A stop in the first 0.5 s waits until then, because the camera gives no frame for an earlier one.

### Changed

- **ToupTek and Altair cameras: `CanStopExposure` now reads false** (AlpacaCore, issue #4188): the camera cannot end a frame early and keep it, so `StopExposure` threw the frame away. It now raises `MethodNotImplemented`; use `AbortExposure`.
