### Fixed (tests)

- **OnStep stop-check cases wait for the check to park** (issue #2960). The OnStep AbortSlew and GOTO-bound stop-check cases now wait until the stop check they started has registered its first wait on the fake clock before they step it. A check thread that the scheduler ran late used to miss steps, so "a second AbortSlew during the first stop check's read keeps its own check" failed sometimes under load. The asserts did not change.
