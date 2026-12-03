### Fixed (tooling)
- **Parallel preflight diagnostics** (CI, issue #3057). Keep each clang-tidy invocation’s diagnostics private so concurrent runs cannot hide a failure.
