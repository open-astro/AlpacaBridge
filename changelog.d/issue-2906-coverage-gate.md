### Added (tooling)

- **CI reports each file whose line coverage dropped against `main`** (CI, issue #2906): the all-vendors coverage job compares a pull request's per-file missed lines with the nearest `main` push run's coverage report and lists every file that lost covered lines, and every new file below 100%, in the job summary and as annotations. It reports only for now, because line coverage still varies between runs of the same source. `scripts/coverage.sh` measures per-file line coverage locally the way CI does, and `gcovr` joins the development prerequisites.
