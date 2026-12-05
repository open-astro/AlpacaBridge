### Fixed

- **QHY Q-Focuser: an empty probe socket no longer reads as about -98 C** (QHY, found by the #2137 rig check): with nothing plugged in the firmware's external-probe value floats between about -87 C and -111 C, and the -100 C no-probe floor from #2032 let readings above it through as a temperature, so `Temperature` sometimes returned -98 C (ConformU: "Temperature < -50.0") instead of reporting no probe. The floor is now -60 C, below anything an observing site reads.

### Added (tests)

- QHY Q-Focuser: every no-probe value the firmware sent on the rig, and the -60 C floor itself, read as no probe; a cold probe just above the floor (-59.999 C, -40 C) still answers.

### Changed (validation)

- **QHY Q-Focuser rig check at 6.0.0-beta.8** (issue #2137): with this fix, ConformU 4.6.0-rc.1 (build 56430) reports 0 errors and 0 issues, and the hardware checks pass: `Position` reads cleanly through the 10 s telemetry silence after a move (#2031), a reconnect right after a move takes about 0.25 s (#2041), and moves beyond MaxStep or below 0 stop at the limit (#2028). One timing miss remains: `Halt` sent right after Connect takes about 1.2 s, because the firmware sends a corrupt duplicate telemetry frame after each telemetry reply; the QHY notes record the cause, and the 2026-11-04 ConformU report stays committed until it is fixed.
