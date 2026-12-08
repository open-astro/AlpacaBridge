### Fixed

- **PrimaLuceLab ALTO cover state after a finished move** (AlpacaCore, vendor `primalucelab`): the driver now drops its open or close target as soon as a status poll finds the cover still at that end. Before, it kept the target, so a move started outside the driver (PrimaLuceLab's software or by hand) more than 120 s after the last command read `CoverState` `Error` ("did not reach its end within 120 s") instead of `Moving`.

### Added (tests)

- **PrimaLuceLab ALTO case** (AlpacaCore): "A finished move does not claim a later outside move".
