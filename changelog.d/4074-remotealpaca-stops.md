### Fixed
- **Remote Alpaca focuser, rotator and dome: Halt and AbortSlew are sent again when they get no answer** (AlpacaCore, issue #4074): one lost request left the device on the other server moving. Each stop now uses `put_stop()`, with three tries of 2 s in all, then raises the error; an error answer from the other server or a refused connection is not tried again.
