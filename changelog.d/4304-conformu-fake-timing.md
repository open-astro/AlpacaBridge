### Fixed (CI)

- **A fake ConformU camera run no longer fails on ConformU's own wait** (scripts, CI, issue #4304): ConformU's camera test keeps a .NET thread asleep for up to 1 s after each StartExposure, so a series of refused exposures used up its threads on the 4-CPU runner and its next call went out late. The nightly run counted that wait as a 1.030 s Disconnect of the ToupTek camera and failed. `scripts/run_fake_conformu.sh` and the `/conformu` procedure now start ConformU with at least 64 threads. No driver or server change.
