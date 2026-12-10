### Changed (tooling)

- **Nightly build: the ASan + UBSan tests run as three shards**, CI. The single job took 114 minutes on 2026-12-07 (17 of build, 81 of tests, 15 for the rerun). Each shard now builds and runs a third of the tests (`CTEST_SHARD`, as the pull request CI does), keeps its own rerun-alone verdict, and may run 90 minutes.
