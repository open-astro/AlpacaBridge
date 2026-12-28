### Fixed (tests)

- **The random mount command tests accept a mount that lands by itself** (AlpacaCore, issue #3715). A GOTO can end before the driver gives up on a missed AbortSlew. The driver then finds the mount at rest and correctly reports no error. The nightly Bisque run failed on this case. A sequence now also runs until it has injected every fault, and waits longer for a Sky-Watcher mount that does not answer.
