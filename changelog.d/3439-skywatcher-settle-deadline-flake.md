### Changed (internal)

- **Tests: the SkyWatcher settle loop's deadline exit now runs on every run**, issue #3439. The `remaining <= 0` exit in `settle_serial()` ran only when the settle window happened to close before the loop polled again, so the full-line-coverage check failed on `skywatcher_protocol_wrapper.cpp:1328` on some runs. A new section stalls the interrupted settle poll 250 ms, past the 200 ms window, so the loop always re-enters with no time left. No driver behaviour changes.
