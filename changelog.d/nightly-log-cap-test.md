### Fixed (tests)
- **SynScan: two MoveAxis cap tests no longer fail on a busy runner** (AlpacaCore, #3837): they moved the fake clock before the new cap body waited on it, so the cap sent no stop.
### Fixed (CI)
- **Nightly build: the ASan + UBSan shards finish** (AlpacaHTTP tests): `test_log_size_cap` ran past the 900 s test limit and then ran again for 460 s, so shard 3 was cancelled at 90 minutes. Its slowest case now starts from 997 parts on disk and does not log them one by one. A shard may now run 120 minutes.
