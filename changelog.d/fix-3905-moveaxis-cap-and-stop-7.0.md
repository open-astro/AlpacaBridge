### Fixed
- **ZWO AM: a MoveAxis keeps its time limit through Sync, SetPark, Unpark and a stop that fails** (AlpacaCore, issue #3905): Sync, SetPark and Unpark during a MoveAxis cancelled the 60 s time limit of the axis, so the axis could move with no limit. An AbortSlew or a MoveAxis at rate 0 that could not be sent, and a MoveAxis renewal that failed, did the same. The time limit now ends only when a stop was sent. When the mount refuses a Sync because it moves, the driver sends a stop; Slewing now reads false when the mount is at rest after that stop.
- **iOptron: MoveAxis at rate 0 sends its stop before the status checks** (AlpacaCore, issue #3905): a MoveAxis at rate 0 sent no stop when the status read failed or when a link fault was recorded. The stop now goes out first, and the same errors are reported after it. An AbortSlew that cannot be sent no longer cancels the MoveAxis time limit.

### Added (tests)
- **MoveAxis time limit and stop cases** (issue #3905): 8 test cases in `test_zwo_telescope_clock.cpp` and `test_ioptron_telescope.cpp`.
