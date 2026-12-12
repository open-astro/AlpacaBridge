### Fixed

- **Camera PercentCompleted log level** (AlpacaCore), issue #3570. A `PercentCompleted` read while a camera is not exposing logged an ERROR line on every poll, for a refusal the ICameraV4 contract requires. `CameraDriver::get_percent_completed_checked()` now throws it as "asked too early", so the router logs it at DEBUG; the client still gets the same `InvalidOperation` and message. The Remote Alpaca camera, whose stored refusal reached the client first, is flagged the same way.
