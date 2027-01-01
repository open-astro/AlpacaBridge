### Added (tests)

- **Tests for the mount and camera fixes of 1 January that the weekly mutation run would miss** (AlpacaCore, issue #4125). New checks for the Sky-Watcher, Celestron, iOptron and Remote Alpaca mounts cover which axis keeps its rate after a refused stop, and when the next Connect owes a stop. A ZWO camera check covers when the replug advice is not given. The other survivors have a written reason in `scripts/mutation_baselines/`, and the rows of the weekly job follow the new line numbers.
