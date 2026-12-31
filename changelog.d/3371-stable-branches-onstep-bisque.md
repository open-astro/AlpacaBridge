### Changed (tests)

- **OnStep and Bisque branch coverage no longer depends on thread timing** (AlpacaCore, vendors `onstep` and `bisque`): three new test cases, and one existing case made exact, drive the branches that CI's coverage runs took only by chance. The OnStep driver builds its never-destroyed shared objects before `main()`, not at their first use. Two Sky-Watcher cases and one iOptron case from #4377 no longer fail on a slow machine. No driver behaviour changes (#3371).
