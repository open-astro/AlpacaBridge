### Changed (tooling)

- **Weekly Mull run: at most 24 rows at a time**, CI. A full run (57 rows) held 44 arm64 runners at once on 2026-12-07, and pull request CI and the merge queue waited behind it. `strategy.max-parallel: 24` leaves about half the account's concurrent jobs free. The run then takes longer overall (rows go in waves); each row's 360-minute job bound is unchanged.
