### Changed (tests)

- **GPhoto and ToupTek camera branch coverage no longer depends on thread timing** (AlpacaCore, vendors `gphoto` and `touptek`): one new test case, and two existing cases made exact, drive the branches that CI's coverage runs took only by chance. The GPhoto camera driver gets one test hook, empty in production. No driver behaviour changes (#3371).
