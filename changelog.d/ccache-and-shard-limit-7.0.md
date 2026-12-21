### Fixed (CI)
- **Compiler caches: drop the entries a build did not use before saving** (issue #3827, backport of #3829): every CI and nightly job that saves a ccache directory first runs `ccache --evict-older-than 7200s`, so the saved cache holds one commit's build and not everything up to `CCACHE_MAXSIZE`. Before this, each `stable/7.0` push saved about 5 GB, which evicted `main`'s caches from GitHub's 10 GB.
- **All-vendors test shards: the time limit is 40 minutes, not 30** (issue #3802, backport of #3824): with no compiler cache to restore, a shard passed all its tests and was then cancelled at 30 minutes while it collected coverage.

### Fixed (tests)
- **Serial fakes: a pulled fake's port number is not given to another test** (AlpacaCore, issue #3802, backport of #3824): a fake that was unplugged now keeps its `/dev/pts/N` reserved until it is destroyed, so a driver that reconnects to the old path cannot open and lock another test's port ("Device or resource busy").
- **Remote Alpaca fake dome: a slew lasts 5 s, not 2 s** (AlpacaCore, backport of #3824): ConformU checks Slewing 3 s after it starts the slew it aborts, and the fake dome could stop before that.
