### Fixed
- **WandererAstro SFW filter wheel: a long move no longer reads as a dead link** (issue #2145). The wheel sends nothing while it moves, and the first move after a connect homes the wheel first, which took up to 19 s on an SFW36S. That outlasted the 10 s link watchdog, so `Position` raised "communications compromised" near the end of the move. While a commanded move has not reported its slot the watchdog now waits 30 s; an idle wheel still faults after 10 s without a status frame.

### Added (tests)
- A WandererAstro SFW test that a move silent for more than 10 s reads as moving, that it faults past 30 s, and that an idle wheel faults after 10 s again once the move has arrived.

### Changed (validation)
- **SFW36S re-validated at 6.0.0-beta.8** (issue #2145): ConformU 4.6.0-rc.1 (build 56430) on the ToupTek StellaVita, firmware 20260124, 0 errors / 0 issues / 0 timing; the report replaces the 4.4.0 run. While disconnected `Position` answers `NotConnected` and `DeviceState` is empty (#1478), and `Position` stays fast mid-move (#1072). A pulled USB cable on 6.0 latches the link fault but leaves `Connected` true until the client disconnects; `main` has the fix (#1988).
