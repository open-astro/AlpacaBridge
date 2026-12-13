### Fixed
- **PrimaLuceLab ALTO: a Connect without the 12 V supply says so** (AlpacaCore), issue #3601. An ALTO without 12 V answers every `MOT1` get with `{"ERROR":"12V_PowerSupply_Error"}`. The state poller swallowed the reason, and Connect failed with `PrimaLuceLab ALTO did not answer the first status poll`, which reads as a dead link. Connect now reports the failed poll's reason: `PrimaLuceLab ALTO's first status poll failed: PrimaLuceLab ALTO did not report POSITION: the unit reports no 12 V power (12V_PowerSupply_Error); plug in its 12 V supply, then Connect again`. That's the same wording the focuser uses. Every failed first poll now gives its reason the same way, so a unit that never answers reads `PrimaLuceLab ALTO's first status poll failed: PrimaLuceLab ALTO did not answer {...}`, with the request it sent.

### Added (tests)
- **PrimaLuceLab ALTO: Connect without 12 V names the missing supply** (issue #3601). The fake ALTO's `refuse()` takes the refusal's reason.
- **PrimaLuceLab ALTO: Connect to a unit that never answers the status poll says so** (issue #3601). The fake ALTO's new `silence()` leaves matching requests unanswered while the handshake still completes.
