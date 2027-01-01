### Changed (CI)

- **clang-tidy checks several changed files at a time** (.github, scripts). The job ran one file at a time and passed its limit of 25 minutes on a merge down with 40 changed source files (#4401). It now runs one process per core, with the same checks.

### Fixed (CI)

- **The local pre-flight no longer skips a check on a long list of changed files** (scripts). In about 1 of 75 runs with 152 changed files it took the list as empty, and skipped clang-format or the workflow check (#4401).
