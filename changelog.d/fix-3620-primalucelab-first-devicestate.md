### Fixed
- **PrimaLuceLab focuser: the first DeviceState after Connect stays within ConformU's 0.1 s target** (AlpacaCore), issue #3620. On a SESTO SENSO 3 SC, which answers each get in about 35 ms, the first `DeviceState` made three serial exchanges (the status frame, `EXT_T` and `NTC_T`) and took 0.10 to 0.135 s. Connect now also reads the temperature and keeps it, together with the status frame it already read. The first `DeviceState` serves both from there, and the external-probe check is done before any client asks.

### Added (tests)
- **PrimaLuceLab focuser: DeviceState after Connect uses the reading Connect took** (issue #3620): no exchange right after Connect, no temperature exchange inside the 2 s temperature cache, and after it the motor sensor only, with no `EXT_T`.

### Changed (docs)
- **PrimaLuceLab SESTO SENSO 3 SC re-validated for 7.0** (issues #3484 and #3620): ConformU 4.6.0 on the rig (Raspberry Pi, Linux arm64) against 7.0.0-beta.2 with this fix, firmware 1.0.9, gave 0 errors, 0 issues and every member within its timing target. The report replaces the 6.0.0-beta.8 one.
