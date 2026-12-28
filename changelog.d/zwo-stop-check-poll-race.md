### Fixed (tests)
- **A ZWO AM stop check test no longer fails on a slow host** (AlpacaCore tests): "a stop check that cannot start is tried again and warns once" could begin its `AbortSlew` in the middle of the driver's first status poll. The poll then also tried to start the stop check, and the warning came two times. The test rig now waits until the poll has ended.
