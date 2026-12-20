### Fixed (CI)
- **Nightly build: the ASan + UBSan shards finish** (AlpacaHTTP tests): `test_log_size_cap` ran past the 900 s test limit and then ran again for 460 s, so shard 3 was cancelled at 90 minutes. Its slowest case now starts from 997 parts on disk and does not log them one by one. A shard may now run 120 minutes.
