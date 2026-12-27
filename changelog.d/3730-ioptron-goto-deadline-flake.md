### Fixed (tests)

- **Two iOptron GOTO deadline tests wait for the deadline watchdog before they move the fake clock** (AlpacaCore, issue #3730). The watchdog reads the clock, then waits for its deadline less that reading. A clock step in that gap pushed the deadline back by the step, so the test advanced past where it expected the stop and saw none. The race failed once in CI. A forced 1 s delay in the watchdog makes it fail every time.
