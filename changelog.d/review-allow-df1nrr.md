### Changed (tooling)

- **Claude review runs on df1nrr's pull requests**, CI. The review action also requires the account that pushed the commit to have write access unless it is on `allowed_non_write_users`. df1nrr has read access and was not listed, so every review of their PRs (#3303, #3277) failed with "Actor does not have write permissions to the repository", re-runs included. The trust job (the `safe-to-review` label) stays the gate.
