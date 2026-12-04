### Added (tests)
- **Celestron dew heater: a run of unacknowledged regulator writes is pinned to one WARN** (tests, refs #3169, #3170): the second and later failures of a run log at DEBUG, which no case reached, so the file sat at 635/639 lines in the merge queue. The driver also drops a branch for turning Regulate off without a restore, which no state can reach.
