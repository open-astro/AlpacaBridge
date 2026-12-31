### Fixed (tests)

- **A QHY cooler test no longer fails at random in CI** (AlpacaCore). The exposure of the fake camera ended after 1 s, not after 600 s. The cooler could then send its set point before the test expected it.
