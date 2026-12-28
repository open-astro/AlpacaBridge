### Fixed
- **SynScan: a mount that may still be moving keeps its owed stop until the polls show it stopped** (AlpacaCore, issue #3769): when a stop after a motion fault could not be verified, the next status poll that the hand controller answered cleared the record of it, even when that poll still showed motion. A link lost after that left the mount moving, and the next Connect sent no stop. The record now clears only when the polls pass the same test as the AbortSlew stop check: no GOTO in progress, and two positions at least 500 ms apart that agree.

### Fixed (tests)
- **Sky-Watcher serial held-exchange test pauses the status poll before Connect** (AlpacaCore, issue #3768): the test paused the poll after Connect had started it, so a poll cycle already under way could close the link before the test checked that it was still open.
