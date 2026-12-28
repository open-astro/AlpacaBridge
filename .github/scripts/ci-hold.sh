#!/usr/bin/env bash
# Exits 1 when the pull request that this run belongs to carries `ci-hold`.
#
# The label is read live, not from the event payload: a re-run keeps the payload
# of the first run, so CI could never resume from it. A failed lookup means not
# held, so CI runs.
# Only a PR into main can be held. Its skipped build jobs run in the merge
# queue before the merge; a stable branch can have no queue, and there a
# skipped job would satisfy its required check for good.
# Needs GH_TOKEN with pull-requests read. scripts/tests/test_ci_hold.py runs it.
set -euo pipefail

if [ "${GITHUB_BASE_REF:-}" != main ]; then
  exit 0  # empty on every event except a pull request
fi
pr="$(jq .pull_request.number "$GITHUB_EVENT_PATH")"
if gh api "repos/${GITHUB_REPOSITORY}/issues/${pr}/labels?per_page=100" --jq '.[].name' | grep -xF ci-hold > /dev/null; then
  echo "::error::CI is on hold: this pull request carries the ci-hold label. Remove the label to run CI."
  exit 1
fi
