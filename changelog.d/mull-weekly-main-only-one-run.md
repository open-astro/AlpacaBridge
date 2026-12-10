### Changed (tooling)

- **Weekly Mull run: main only, one run at a time, the newest wins**, CI, refs #3259. `mutation-weekly.yml` now runs its jobs only on main, and a newer run on main cancels the older one (`cancel-in-progress: true`). A dispatch on any other branch gets its own concurrency group, so it cannot cancel main's run, and every job skips it. Before, one repo-wide group with `cancel-in-progress: false` queued a newer run for hours behind an older one, and runs on test branches also ran the full matrix.
