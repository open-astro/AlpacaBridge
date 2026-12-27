### Fixed (CI)

- **A Celestron slew deadline test no longer fails at random** (merge queue run 51192276095): the test could advance its clock before the slew had read the start of its deadline. It now waits until the slew is running.
