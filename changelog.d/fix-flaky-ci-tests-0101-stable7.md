### Fixed (tests)

- **Two telescope tests and one coverage check no longer fail at random on a slow CI machine** (AlpacaCore). The Sky-Watcher test of a stop that is not confirmed fails every status read until the check ends. The OnStep test of the getters holds the reply of the mount and does not measure time. A ZWO test now always runs the line for a stop on a closed link.
