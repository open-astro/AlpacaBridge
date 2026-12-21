### Breaking changes
- **Clients that set `Connected=false` can now receive a `DriverException` when teardown is still running** (AlpacaHTTP, issue #3833). **After upgrading: Wait for `Connecting` to clear before reconnecting.**

### Fixed
- **The last client's disconnect wait ends when the server stops** (AlpacaHTTP, issue #3833). The router also checks for unfinished teardown at the eight-second deadline. For the changed reply, see Breaking changes.
