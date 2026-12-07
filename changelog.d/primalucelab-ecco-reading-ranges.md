### Fixed

- **PrimaLuceLab ECCO2 reading ranges** (AlpacaCore, vendor `primalucelab`): a reading out of its range is no reading, the same as `N.A.`: temperatures (`Ta` and the probes) outside -50 to +85 degC, `Ha` outside 0 to 100 %, `Pa` outside 300 to 1100 hPa. The property reads `DriverException`, a probe reads `null` in `eccoprobes`, and the rest of the packet still reads. Before, six-digit line noise such as `Ta -999999` was served as -9999.99 degC (#3323).

### Added (tests)

- **PrimaLuceLab ECCO2 cases** (AlpacaCore): "a reading out of its range is no reading" (each limit and one hundredth past it) and "a value out of its range is not served". "an over-long reading is no reading" now uses zero-padded in-range values, so it still checks the length bound alone.
