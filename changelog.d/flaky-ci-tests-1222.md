### Fixed (tests)
- **Sky-Watcher SynLink: a lost-poll test no longer fails on a busy runner** (AlpacaCore): the case stepped the clock before the poll that the power-on started had parked. The poll then missed every step, the loss never latched, and the Connect took over the silent wrapper. The case now waits for the poll to park first.
