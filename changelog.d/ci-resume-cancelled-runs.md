### Fixed (tooling)

- **Removing `ci-hold` restarts cancelled runs too** (CI, `.github/scripts/ci-resume.sh`, issue #4220): the script re-ran only failed runs, so a held PR whose runs someone had cancelled stayed without CI. A GitHub API error while it waits now stops it, where it used to poll until the job timeout.
