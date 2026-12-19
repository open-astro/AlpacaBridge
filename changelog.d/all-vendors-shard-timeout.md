### Fixed (CI)
- **All-vendors test shards get 45 minutes instead of 30** (CI, refs #3827, PR #3820): without a compiler cache to restore, a shard compiles every file and takes 29 to 30 minutes, so the job limit cancelled it after its tests had passed and the merge queue dropped the pull request. A shard with a warm cache still takes 12 to 19 minutes.
