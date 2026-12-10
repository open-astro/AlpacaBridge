### Fixed

- **PrimaLuceLab ECCO2 over-long readings** (AlpacaCore, vendor `primalucelab`): a `Ta`, `Ha`, `Pa` or probe field longer than six digits (line noise) is no reading, and the property reads `DriverException`. Before, it served a huge value (`Ta 123456789` read 1234567.89 degC). The same bound now covers `St` through one constant.

### Added (tests)

- **PrimaLuceLab ECCO2 case** (AlpacaCore): "an over-long reading is no reading".
