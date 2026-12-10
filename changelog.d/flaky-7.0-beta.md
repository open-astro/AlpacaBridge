### Fixed

- **ZWO mount: jogging both axes could leave Tracking off (#3409)**. `MoveAxis` saved the cached Tracking state on every first jog of an axis. When a poll landed between the Right Ascension and Declination jogs, the cache already held the Tracking the first jog dropped, so the second jog saved `false` and, if the first axis was stopped first, the final stop restored `false`. A jog that starts while the other axis already holds a saved state no longer overwrites it. The saved state also goes to the other axis when a jog ends by its time limit, not only by `MoveAxis(axis, 0)`.

### Fixed (tests)

- **The SynScan RA landing test no longer races its Tracking write (#3410)**: the test now steps virtual time only after the writer thread holds its wire-turn ticket.
- **The WandererAstro Cover back-off scan test no longer cuts the link before the probe has read (#3411)**: the case now cuts only after the probe's first counted read, not at the registry claim that comes before `open()`.
- **The SynScan unreadable-slewing-flag slew test no longer hangs under load (#3412)**: the test steps the fake clock only while the slewer's own thread waits on it, and aborts the slew if it does not finish.
