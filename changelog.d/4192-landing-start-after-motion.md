### Fixed
- **SynScan: a jog, a pulse, a Park or an aborted GoTo ends the known start of the next GoTo** (AlpacaCore, issue #4192). For 3 s after a landing, the driver could take the landing position as the start of a GoTo although the mount had moved since. It could then repeat a GoTo that it must report as failed.
