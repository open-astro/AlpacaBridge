### Changed

- **SynScan: SideOfPier is confirmed correct south of the equator**, SynScan telescope driver, issue #1754. A rig reading at a southern site (EQM-35 Pro on a V4 handset, firmware 6.04, 6.0.0-beta.8) gave `W` at HA +2 h (SideOfPier pierEast) and `E` at HA -2 h (pierWest), which is the ASCOM pointing state. The mapping does not change. The TODO that said it might need a southern-hemisphere mapping is replaced by a note that cites the reading.
