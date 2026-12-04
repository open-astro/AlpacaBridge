### Changed (tooling)

- **Enforce full per-file line coverage** (CI, issue #2906 and issue #2942). The required all-vendors check rejects uncovered executable lines on pull requests, pushes, and merge-queue commits. Pull requests also fail when a measured file loses coverage against its base.
