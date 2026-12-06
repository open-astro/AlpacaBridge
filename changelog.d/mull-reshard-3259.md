### Changed (tooling)

- **Weekly Mull baselines: three survivors triaged and four stale entries removed**, CI, refs #3259. After run 47633472569 the SVBONY, Player One and WeeWX baselines take one proven survivor each, and four entries that no longer survive leave the WeeWX and gphoto baselines, so the weekly `compare` job stops failing on them. The row split for the same run landed in #3285.
