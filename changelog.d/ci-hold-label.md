### Added (tooling)

- **`ci-hold` label: hold CI on one pull request** (CI, `.github/scripts/ci-hold.sh`, `.github/workflows/ci-resume.yml`, issue #4217): while the label is on a PR into `main`, the build, test, sanitizer, CodeQL, fake ConformU and suite-install jobs and the Claude review do not run for it. When the label comes off, `ci-resume.yml` re-runs them without a new push. The merge queue still builds every PR before it merges.
