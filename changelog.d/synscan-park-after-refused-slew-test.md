### Fixed (tests)
- **SynScan: the test of a Park after a refused slew waits for the slew to end** (issue #2412): the driver stores the error of the slew just before its task ends, and refuses SetPark until then. On a slow host the test called SetPark too early.
