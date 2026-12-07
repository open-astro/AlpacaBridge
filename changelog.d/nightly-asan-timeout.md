### Changed (tooling)

- **Nightly build: the ASan + UBSan job may run 150 minutes**, CI. The 2026-12-06 nightly (run 47646184833) was cancelled at the 90-minute limit with 8194 of 9042 tests done (17 minutes of build, 70 of tests), and the three nightlies before it took 86 to 90 minutes. Nothing hung: `test_log_size_cap` (836 s) and `test_routing` (704 s) under ASan set the tail as the suite grows.
