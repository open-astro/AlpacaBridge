### Fixed (tests)
- **SynScan: two MoveAxis cap tests no longer fail on a busy runner** (AlpacaCore): they moved the fake clock before the new cap body waited on it, so the cap sent no stop.
