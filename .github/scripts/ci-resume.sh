#!/usr/bin/env bash
# Re-runs what `ci-hold` stopped on a pull request's head, in the newest run of
# each held workflow: the failed jobs and the jobs that need them, or the whole
# run when someone cancelled it. The review comes last, because it reads the
# results of the finished CI run.
#
# Usage: ci-resume.sh <owner/repo> <pull request number> <head sha>
# Needs GH_TOKEN with actions write and pull-requests read.
# scripts/tests/test_ci_hold.py runs it.
set -euo pipefail

repo="$1"
pr="$2"
sha="$3"
poll="${CI_RESUME_POLL_SECONDS:-30}"

# Prints "<run id> <conclusion>" of the workflow's newest run on the head, once it has finished.
finished() {
  local run state
  run="$(gh api "repos/${repo}/actions/workflows/$1/runs?head_sha=${sha}" \
    --jq '[.workflow_runs[] | select(.event | startswith("pull_request"))][0].id // empty')" || return 1
  [ -n "$run" ] || return 0
  # GitHub refuses to re-run a run that is still going.
  while state="$(gh api "repos/${repo}/actions/runs/${run}" --jq '"\(.status) \(.conclusion)"')" || return 1; [ "${state% *}" != completed ]; do
    sleep "$poll"
  done
  echo "${run} ${state#* }"
}

resume() {
  local last run="" conclusion=""
  last="$(finished "$1")"  # on its own line, so a failed lookup stops the script
  read -r run conclusion <<<"$last"
  case "$conclusion" in
    failure) set -- "$1" --failed ;;
    cancelled) ;;
    *) echo "$1: nothing to resume."; return 0 ;;
  esac
  # A re-run of an old head would cancel the new head's run (same concurrency group).
  if [ "$(gh api "repos/${repo}/pulls/${pr}" --jq .head.sha)" != "$sha" ]; then
    echo "The pull request has a newer head, which runs CI itself."
    exit 0
  fi
  gh run rerun "$run" "${@:2}" --repo "$repo"
  echo "$1: run ${run} resumed."
}

for workflow in ci.yml codeql.yml conformu-fake.yml suite-install.yml; do
  resume "$workflow"
done
sleep "$poll"
finished ci.yml > /dev/null
resume claude-review.yml
