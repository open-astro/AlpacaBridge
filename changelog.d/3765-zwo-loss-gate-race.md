### Fixed (tests)
- **ZWO camera delayed-loss tests read the gate's `timed_out` flag under its lock** (AlpacaCore, issue #3765): the test thread read the flag without the mutex that the exposure body holds when it writes it, which ThreadSanitizer reports as a data race. Both test cases that use the gate now read it through a locked accessor.
