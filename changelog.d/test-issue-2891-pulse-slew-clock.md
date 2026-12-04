### Fixed (tests)

- Advance the fake clock when the blocking SynScan slew is waiting. This keeps the pulse supersession and target replacement tests from hanging on a busy runner.
