### Fixed (tests)

- **Four camera tests no longer race on a callback of the fake SDK** (AlpacaCore, issue #3750). Two SVBONY pulse-guide tests reset the callback while the pulse thread could still call it, a SVBONY abort test and a ToupTek StartExposure test replaced it while a driver thread was running. Each now sets the callback before the driver thread exists and switches it with an atomic, as #3717 did for Player One. The other ZWO, QHY, SVBONY, ToupTek and GPhoto assignments were checked and are ordered by a join or a thread start.
