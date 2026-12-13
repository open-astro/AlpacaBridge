### Fixed
- **A failed Connect no longer turns later clients away** (AlpacaCore, AlpacaHTTP), issue #3619. After a failed Connect, `GET Connecting` raised that failure on every read until a client sent a new Connect or Disconnect (#776), with no time limit. A client that reads `Connecting` before it connects, as ConformU does, was given an earlier attempt's failure and stopped without ever connecting: on the fork rig, eight ConformU runs over 50 minutes failed on a SESTO SENSO 3 SC that had been fine for most of that time. The failure is now raised for 30 s (`AsyncConnectable::kConnectingErrorHold`), long enough for the client that sent the Connect to poll it. `LastConnectError` on the management API still keeps it.

### Added (tests)
- **AsyncConnectable: a failed connect is raised for a limited time only** (issue #3619): it stands just inside the 30 s, is gone at 30 s while `LastConnectError` keeps it, and a new failed Connect gets its own full window.
