### Changed (tooling)
- **The review bot no longer prints its full session to the public job log** (CI): `claude-review.yml` had `show_full_output: true` as a temporary aid to find an authentication error in October 2026. The line is removed, so the action uses its default.
