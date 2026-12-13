### Changed

- **OnStep: `RightAscensionRate` and `DeclinationRate` are read-only** (AlpacaCore, issue #3614): `CanSetRightAscensionRate` and `CanSetDeclinationRate` are now false on every firmware, and writing either property throws `PropertyNotImplemented` (`NotConnected` while disconnected) without sending anything to the mount. OnStepX eases a small tracking-rate change over several seconds, so a client-set offset could not be served or verified accurately. The getters still report the mount's own offsets, `RightAscension`, `Declination` and `DeviceState` are the polled position again (the commanded rate-offset position model of #2241 is removed from OnStep), and a `TrackingRate` change still zeroes a non-zero offset first. Client-set offsets such as comet tracking are not available on OnStep; see Breaking changes.

### Breaking changes

- **OnStep: client writes to `RightAscensionRate` and `DeclinationRate` now fail** (AlpacaCore, issue #3614): a client that set a rate offset on an OnStepX mount now gets `PropertyNotImplemented` and the mount keeps its own offsets. There is no upgrade step.
