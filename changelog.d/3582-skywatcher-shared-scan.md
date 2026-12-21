### Breaking changes
- **A saved Sky-Watcher serial index can select a different mount** (AlpacaCore, issue #3582). Raw USB ports without a by-id name are now counted with every ttyUSB port before any ttyACM port; before, ttyACM0 came before ttyUSB0. Two by-id names for one port now count once, and ports numbered 10 or higher are now counted. One mount alone is not affected. **After upgrading with two or more Sky-Watcher mounts on USB, verify the selected mount before you command motion.** Correct the auto-detect index or set an explicit serial path.

### Changed
- **Sky-Watcher serial auto-detect uses the shared scan** (AlpacaCore, issue #3582). It probes the matching ports concurrently and checks all numbered ttyUSB and ttyACM ports. It still tries 9600 baud first, then 115200 baud. By-id names that contain `0483` or `CH341` now match, as raw ports with those ids already did. The line with the model, firmware and baud rate is now at DEBUG level.
