### Fixed (tests)
- **`test_log_size_cap` no longer runs near the 900 s test limit under ASan** (AlpacaHTTP tests): its slowest case now starts from 997 log parts on disk and does not log them one by one. A run that crossed midnight repeated a case and timed out.
