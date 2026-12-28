### Fixed (tooling)
- **Local checks catch more failures before a push** (CI, issue #4172). `/pr-checker` now runs the quick pre-flight on every branch. The pre-flight runs the missing Python self-tests and unit tests, and checks decision records when you supply a PR body. The docs drift check flags new static checks that the pre-flight omits without an explicit exception.
