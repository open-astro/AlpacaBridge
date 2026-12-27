### Fixed (tests)
- **ZWO: the lost-link mount tests no longer fail at random in CI** (AlpacaCore): 14 loops read `Connected` and then waited for the status poll, but the poll ends itself when it finds the lost link, so a poll that ended between the two steps left nothing to wait for. They now step the clock with the shared `step_until()`, which also stops when the driver has noted the loss.
