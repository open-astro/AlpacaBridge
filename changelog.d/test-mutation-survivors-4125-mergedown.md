### Added (tests)

- **Tests for the mount, switch and slew fixes of 7.0.1 that the weekly mutation run would miss** (AlpacaCore, issue #4125). New cases for the ZWO, Celestron, Sky-Watcher, SynScan and Bisque mounts check which axis still owes a stop after a lost or failed command, what Tracking reads after it, and that a slew is not reported as landed halfway. A Gemini PDH case checks that an old output value does not come back. The other survivors have a written reason in `scripts/mutation_baselines/`, and the rows of the weekly job follow the new line numbers.
