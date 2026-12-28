### Fixed

- **Sky-Watcher: AbortSlew keeps Tracking on** (AlpacaCore, issue #3749). AbortSlew during a GOTO, a Sync or the settle time after a slew left Tracking off. AbortSlew with nothing moving also turned Tracking off. ASCOM says that an equatorial slew starts and ends with Tracking on, so a client that aborted a GOTO got a mount that did not track and refused the next GOTO. AbortSlew now turns tracking back on if it was on before, as it did after a MoveAxis. After a Park or FindHome, and after a stop that failed, Tracking stays off. iOptron got the same fix in #2000.
