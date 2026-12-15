### Changed (docs)

- **Remote Alpaca 7.0 validation** (issue #3493). All ten proxied device types now have a ConformU 4.6.0-rc.1 report against the ASCOM Alpaca Simulators 0.4.0 on the 7.0 code on Linux arm64 (0 errors, 0 issues, 0 timing issues). The Dome, Switch and Telescope reports are new. The Switch report was made with the simulators' switch 0 set to a 0 s change time, because its default of 3 s misses ConformU's 1 s target by itself. The Telescope report has its site, site-derived and clock values redacted.
