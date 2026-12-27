### Changed
- **Weekly Mull job fails early on an over-committed row** (CI, issue #3516): a new step right after checkout in `mutation-weekly.yml` runs `.github/scripts/mull-memory-check.sh`, which fails the row within seconds, naming it and its `workers` and `memory_max`, when workers times `memory_max` is over the runner's MemTotal less a margin the script sets, instead of losing the runner hours in as 16 workers at the 3G default did (#3274).

### Added (tests)
- **Mull memory check cases** (issue #3516): eight `scripts/tests/test_mull_memory_check.py` cases run the check against a fake `/proc/meminfo`: 16 workers at the default cap fail, 16 at 768M and 4 at 3G pass, the `nproc` default, the size suffixes (K, M, G, T and plain bytes), a leading zero read as decimal as systemd does, and malformed `workers` or `memory_max`.
