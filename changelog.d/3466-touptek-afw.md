### Changed (docs)

- **ToupTek AFW filter wheel 7.0 validation** (issue #3466). The AFW-M ConformU report now covers 7.0 on Linux arm64 (0 errors, 0 issues, 0 timing issues). A USB cable pull now has a recorded result: the wheel reports a fault within a few seconds and a lost link 30 s later, and Connect brings it back. The known reconnect hang (#3234) was seen again; each time `Position` reported it after 15 s and a disconnect and connect recovered the wheel.
