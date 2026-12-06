### Fixed (tests)

- **SynScan: the refused site, time and Sync write test counts only write commands**, refs #3288. "site, time and Sync writes are refused while the mount moves" compared the handset's total request count before and after the refused writes; a status read by the still-running GOTO body or the MoveAxis cap could land in between (`13 == 12` on #3288's arm64 CI). It now counts the `W`, `H`, `s` and `S` commands, so it still fails if a refused write reaches the mount.
