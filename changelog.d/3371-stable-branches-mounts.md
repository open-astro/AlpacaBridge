### Changed (tests)

- **Celestron, iOptron and Sky-Watcher mount branch coverage no longer depends on thread timing** (AlpacaCore, vendors `celestron`, `ioptron` and `skywatcher`): 11 new test cases, and three existing cases with a second leg, drive each branch of the NexStar, iOptron and Sky-Watcher telescope drivers that CI's coverage runs took only by chance. The Celestron telescope driver gets one empty test seam. No driver behaviour changes (#3371).
