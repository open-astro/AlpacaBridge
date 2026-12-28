### Breaking changes
- **A saved iOptron serial index can select a different unit** (AlpacaCore, issue #3580). The iEAF, iEFW and mount scans now count multiple by-id names for one port only once. **After upgrading:** Check the selected unit and update any affected auto-detect index before operating it.

### Changed
- **The iOptron iEAF, iEFW, iFR and mount scans check all numbered ttyUSB and ttyACM ports** (AlpacaCore, issue #3580). The mount now probes matching free ports concurrently. For saved entries, see Breaking changes.
