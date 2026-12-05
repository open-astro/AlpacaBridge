### Fixed

- **QHY Q-Focuser: an empty probe socket no longer reads as about -98 C** (QHY, found by the #2137 rig check): with nothing plugged in the firmware's external-probe value floats between about -93 C and -111 C, and the -100 C no-probe floor from #2032 let readings above it through as a temperature, so `Temperature` sometimes returned -98 C (ConformU: "Temperature < -50.0") instead of reporting no probe. The floor is now -60 C, below anything an observing site reads.

### Added (tests)

- QHY Q-Focuser: every no-probe value the firmware sent on the rig, and the -60 C floor itself, read as no probe; a cold probe just above the floor (-59.999 C, -40 C) still answers.
