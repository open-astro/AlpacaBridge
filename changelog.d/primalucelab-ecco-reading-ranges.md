### Fixed

- **PrimaLuceLab ECCO2 reading ranges** (AlpacaCore, vendor `primalucelab`): a reading out of its range is no reading, the same as `N.A.`: temperatures (`Ta` and the probes) outside -50 to +85 degC, `Ha` outside 0 to 105 %, `Pa` outside 300 to 1100 hPa. The property reads `DriverException`, a probe reads `null` in `eccoprobes`, and the rest of the packet still reads. `Ha` from 100 to 105 % (a capacitive sensor's overshoot near saturation, when dew matters) reads 100 %, so Humidity and DewPoint keep a value there. Before, six-digit line noise such as `Ta -999999` was served as -9999.99 degC (#3323).

### Added (tests)

- **PrimaLuceLab ECCO2 cases** (AlpacaCore): "a reading out of its range is no reading" (each limit and one hundredth past it) and "a value out of its range is not served", "a humidity overshoot near saturation reads 100 %". "an over-long reading is no reading" now uses zero-padded in-range values, so it still checks the length bound alone.
