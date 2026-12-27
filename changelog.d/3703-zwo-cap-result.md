### Fixed (tests)

- **ZWO MoveAxis tests wait for the stop result** (AlpacaCore, issue #3703). The tests now wait for each axis worker before advancing the fake clock, so a busy runner cannot check the axis state before the driver publishes the stop result.
