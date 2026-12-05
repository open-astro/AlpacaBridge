### Fixed (tests)

- Cover the SynScan Park failure path when AbortSlew takes ownership while the Park stop command is in flight. This makes the coverage gate independent of thread scheduling for this path. (#3242)
