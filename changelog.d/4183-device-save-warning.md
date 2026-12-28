### Fixed
- **The server warns when it cannot save the device list** (issue #4183). The success text for `configuredevice`, `removedevice` and `updatedevice` now includes a warning if the write fails. The web UI shows the warning after an add, edit or deletion. The change takes effect immediately but can be lost on restart.
