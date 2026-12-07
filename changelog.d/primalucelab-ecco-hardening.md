### Fixed

- **PrimaLuceLab ECCO2 handshake retry and status field** (AlpacaCore, vendor `primalucelab`): a Connect retry now waits out the 1.5 s read spacing too. Before, it went out about 1 s after an unanswered first try, and if the module had taken that try and only the reply was lost, the Connect kept a temperature 1.23 degC low. The `St` status field is parsed only up to six digits: a longer one (line noise) no longer wraps around in the cast to int and reads every probe as Ok, it marks no probe as trusted.

### Added (tests)

- **PrimaLuceLab ECCO2 cases** (AlpacaCore): "a handshake retry waits out the read spacing" (the fake ECCO2 can now lose a reply the module took, and widen its quick-read window) and "an over-long St trusts no probe".
