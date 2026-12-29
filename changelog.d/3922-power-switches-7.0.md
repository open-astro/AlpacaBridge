### Fixed
- **Power ports: two writes to one port at the same moment no longer mix up its state** (AlpacaCore, issue #3922): on the Sky-Watcher SynLink heaters, the iOptron iMate, ToupTek StellaVita and ZWO ASIAIR power ports, two clients that set the same port at the same time could leave the port at one value while `power_port_states.json` kept the other one, and a server start with `powerOnState: restore` then applied the wrong value. On the SynLink, `GetSwitchValue` could also report the wrong one. The port write and its record are now one step: the last write on the port is the one that is reported and saved. A single client sees no change. Tested without hardware, with a test port that can hold a write.

### Added (tests)
- **Concurrent power port writes** (issue #3922): one case for the driver that all these boards share.
