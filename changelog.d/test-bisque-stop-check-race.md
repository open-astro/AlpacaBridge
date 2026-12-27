### Fixed (tests)

- **A Bisque MoveAxis test no longer fails by chance** (AlpacaCore). The test moved the simulated clock by one second while the driver checked that the mount had stopped, so the driver correctly sent the stop again. The test now waits for the check and moves the clock in half-second steps.
