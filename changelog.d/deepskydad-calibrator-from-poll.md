### Fixed

- **Deep Sky Dad flat panel: CalibratorState and Brightness follow the panel** (AlpacaCore, PR #3179 review note): both were the driver's own last command, seeded once at connect, so a light switched outside the driver (the vendor's app, a panel that lost power) read wrong until a reconnect. They are now served from the 500 ms state poll (`[GLON]`, `[GLBR]`), with CalibratorOn/Off still visible at once through the write-through; `CalibratorOn(0)` stays Ready at zero while the panel is dark.

### Added (tests)

- **Deep Sky Dad light changes outside the driver** (AlpacaCore): `test_deepskydad_covercalibrator.cpp` cases for a panel lit, dimmed and darkened outside the driver, and for Ready at zero across polls, an outside light and a reconnect.
