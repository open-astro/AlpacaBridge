### Changed (tests)

- **Branch coverage of the shared code no longer depends on thread timing** (AlpacaCore `util`, vendors `remotealpaca` and `synscan`; AlpacaHTTP): seven new test cases, and one existing case made exact, drive the branches that CI's coverage runs took only by chance. No behaviour changes (#3371).
