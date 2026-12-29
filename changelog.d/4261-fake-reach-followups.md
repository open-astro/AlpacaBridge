### Fixed (CI)
- **A quote at the start of a run list cell no longer hides fake ConformU tests** (issue #4261). `scripts/conformu_fake_reach.py` now reads quotes in `scripts/conformu_fake_runs.tsv` as plain text, so the rows after such a cell stay in the selection.

### Added (tests)
- **Self-test for the fake ConformU changed-file list** (issue #4262). It covers a missing, empty, blank and filled `changed.txt` and the row matrix line the workflow reads.

### Changed (docs)
- **The CI instructions name the script that selects the fake ConformU tests** (issue #4263). `scripts/conformu_fake_reach.py` is now in the description of the files that start the workflow.
