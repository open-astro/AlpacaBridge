### Changed (tooling)

- **Weekly Mull run: one run per branch, the newest wins**, CI, refs #3259. `mutation-weekly.yml` now uses the concurrency group `mutation-weekly-<ref>` with `cancel-in-progress: true`. Before, one repo-wide group with `cancel-in-progress: false` queued a dispatch on main behind a run on another branch, and a newer run waited hours behind an older one on the same branch. Now runs on different branches (main, stable/6.0, test branches) no longer block each other, and a newer run on the same branch cancels the older one.
