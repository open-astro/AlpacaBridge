### Changed (tests)

- **ZWO and QHY branch coverage no longer depends on thread timing** (AlpacaCore, vendors `zwo` and `qhy`): 15 new test cases, and one existing case made exact, drive each branch that CI's coverage runs took only by chance. The ZWO and QHY cameras get a test seam for the exposure body's thread. No driver behaviour changes (#3371).
