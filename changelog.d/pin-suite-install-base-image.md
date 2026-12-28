### Changed (tooling)
- **The suite install test container pins its Debian image by digest** (tests, CI): `scripts/tests/suite_install/Dockerfile` used the moving tag `debian:trixie`, which OpenSSF Scorecard reported in code scanning. Dependabot now updates the digest weekly.
