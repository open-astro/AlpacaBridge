### Changed (tests)

- **Branch coverage of five accessory drivers no longer depends on thread timing** (AlpacaCore, vendors `weewx`, `wandererastro`, `primalucelab`, `gemini` and `svbony`): four new test cases, and one existing case made exact, drive the branches that CI's coverage runs took only by chance. No driver behaviour changes (#3371).
