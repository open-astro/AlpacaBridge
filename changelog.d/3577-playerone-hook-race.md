### Fixed (tests)

- **A Player One camera test no longer crashes at random** (AlpacaCore, issue #3577). The test replaced a callback of the fake SDK while the exposure thread could call it. The crash stopped a weekly mutation run.
