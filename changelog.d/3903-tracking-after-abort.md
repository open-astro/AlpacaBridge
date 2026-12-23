### Fixed

- **Sky-Watcher: `Tracking` = true sent right after `AbortSlew` starts the mount tracking** (SkyWatcher telescope, issue #3903): after an aborted Park or FindHome, or an aborted GoTo with tracking off, a write that came within a moment of the abort read back true while the mount stood still. Checked with a fake mount only.
