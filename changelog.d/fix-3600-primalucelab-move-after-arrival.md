### Fixed
- **PrimaLuceLab focuser: a move sent right after the last one arrives runs at full speed** (AlpacaCore), issue #3600. A SESTO SENSO 3 SC took a GOTO sent 14 ms after the frame that showed it at the last target and ran the whole move at its final-approach creep speed, about 14 steps/s instead of about 2500, so ConformU's "Moving back to starting position" ran past its 300 s timeout. `Move` now sends its GOTO no sooner than 250 ms after the arrival the driver last saw. A move that does not follow an arrival is sent at once.

### Added (tests)
- **PrimaLuceLab focuser: a move right after an arrival waits out the quiet window** (issue #3600): at once, past the window and as a retarget. The focuser cases' task clocks advance on a sleep, so a move after an arrival does not wait on a clock nobody advances.
