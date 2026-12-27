### Changed (tooling)
- **`/bump-release` gives a new `stable/X.Y` its merge queue** (repository process, issue #3980): after it cuts the branch, the skill asks the maintainer to add it to the merge-queue ruleset and to exclude it from the ruleset without a queue. It then reads the live rules of the branch to confirm both changes.

### Fixed (tooling)
- **`/pr-checker` compares a stable PR with its own base** (repository process, issue #3979): the check for a branch that is behind, the conflict merge, and the format, ConformU report and pre-flight commands used `main`, also for a PR into `stable/X.Y`. They now use the base branch of the PR. The up-to-date check in `/bump-release` now reads the current branch, and `/submit-pr` names the base for the ConformU report check of a stable PR. The merge-down check in `/submit-pr` now reads the live rules of the stable branch. Before, it read only the include list of each ruleset, so it could pass for a branch without protection.
