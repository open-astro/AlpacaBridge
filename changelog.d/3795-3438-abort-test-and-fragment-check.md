### Added (tooling)
- **CI fails a PR that adds no changelog fragment** (issue #3438): a `static-checks` step runs `scripts/changelog_fragments.py --check-pr` and names the missing file. Dependabot PRs, release PRs and merge downs are exempt; the list is in `packaging-release.instructions.md`.

### Fixed (tests)
- **Sky-Watcher Sync and AbortSlew case no longer hangs** (AlpacaCore, issue #3795): the case stopped stepping its fake clock when the Sync ended, while `AbortSlew` could still be waiting on that clock. It now steps until both calls have returned.
