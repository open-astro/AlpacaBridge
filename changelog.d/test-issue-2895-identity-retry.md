### Added (tests)
- Add ZWO ASI camera tests for retrying a failed identity save on reconnect and refusing an entry with no camera identity or selection hint.

### Fixed (tests)
- Synchronize the Sky-Watcher cancelled slew with the actual GOTO and worker completion, and synchronize Bisque reconnect tests with their stop worker before advancing virtual time (PR #3066).
