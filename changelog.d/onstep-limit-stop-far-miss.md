### Fixed
- **OnStep: a GOTO a limit stops 600 arcsec to 1 degree from its target is no longer logged as reached** (AlpacaCore, issue #4334). The stop-code landing check used 1 degree while the far-miss judge failed the same GOTO at 600 arcsec, so the log said "reached its target" and `Slewing` raised a far-miss text with no stop code. The landing check now uses 600 arcsec while the far-miss judge still judges the GOTO (1 degree only for a GOTO it does not judge: a SideOfPier flip, a GOTO whose tracking a `Tracking` write changed, a GOTO no status showed running), so such a stop fails with the "OnStep stopped the GOTO ..." text that names the code.

### Changed (docs)
- **OnStep: stale comments and citations** (AlpacaCore, issue #4334). The `:GU#` one-frame stillness comment gives its OnStepX 10.30h reason in place of a rig TODO, the instructions name the current owners of `require_tracking()`, `abort_verify_` and `relink_stop_`, and three OnStepX line citations (`Mount.command.cpp`, `Park.cpp`) are corrected by one line.

### Added (tests)
- **OnStep stop code in the far-miss band** (issue #4334): one test case with four sections (1800 arcsec, within 600 arcsec, and two with a `Tracking` write mid-GOTO).
