### Changed (tests)

- **Deep Sky Dad lit-panel test name matches the driver** (AlpacaCore, PR #3210 review note): `test_deepskydad_covercalibrator.cpp` renames "Connect seeds a lit panel" to "A lit panel reads Ready from the first frame", because the connect no longer seeds the calibrator and the first poll frame is the state. The assertions are unchanged.
