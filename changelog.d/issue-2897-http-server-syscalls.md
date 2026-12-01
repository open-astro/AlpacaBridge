### Fixed
- **AlpacaHTTP server reports a dead listener as stopped** (issue #2897): when the accept loop ended on its own (a select error, or a lost listener that ten rebind attempts could not replace), `is_running()` still read true with nothing listening, so the service kept running without HTTP instead of exiting 1 for systemd to restart it. It now reads false, and `stop()` still joins the reactor, the workers and the RTC timer.

### Added (tests)
- **AlpacaHTTP server system calls** (issue #2897): `Server` makes its socket calls, wake pipe, clock and waits through a per-instance `Server::SystemCalls` table (the real functions by default, so production is unchanged), and `test_server_socket` covers the listener, accept loop, rebind backoff, request framing, reactor poll errors, idle expiry and the orphaned-thread paths through it with no real sleeps. Four guards no input could reach are removed.
