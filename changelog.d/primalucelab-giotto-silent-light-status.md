### Fixed

- **PrimaLuceLab GIOTTO that never answers LIGHT_STATUS** (AlpacaCore, vendor `primalucelab`): since the previous fix, a first `LIGHT_STATUS` get with no reply is asked again on the next frame. A unit that never answers it was asked on every frame, about 1.4 s of timeouts and a warning each time, and a `CalibratorOn` or `CalibratorOff` could wait that long behind the poll. Now three first frames with no reply count as "not reported", as a refusal does at once.

### Added (tests)

- **PrimaLuceLab GIOTTO case** (AlpacaCore): "a LIGHT_STATUS that never answers is given up after three frames". The fake's `ignore()` takes several requests, as `refuse()` does.
