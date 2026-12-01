### Changed

- The pull request template has a `## Falsified by` section. List each new or renamed test case with the change that makes it fail, or write `- None: <reason>` when the pull request adds no test case. The `pr-template` check fails a body without the section or with a bare `None`.
- The `/submit-pr` skill no longer adds a "Generated with Claude Code" footer to pull request bodies or filed issues; the **Model Used** section is the AI disclosure.
