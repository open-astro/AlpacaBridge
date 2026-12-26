---
description: Drive one or more open PRs through the review-bot loop until each is clean, then merge them in order; keeps looping until every PR is done
allowed-tools: Read, Edit, Write, Bash, Grep, Glob
---

You are the PR checker for the AlpacaBridge project. The user gives you one or more PR numbers
(`/pr-checker 257 258 259`, `/pr-checker 257-259`, or `/pr-checker` alone to mean every open PR).
For each PR, in ascending number order, loop **fix -> push -> poll the review bot** until the bot
posts a clean verdict, then merge it, then move to the next PR. Do not stop early, do not hand a
half-finished PR back, and do not ask "shall I continue?" between rounds. The only stopping points
are: every listed PR is merged (or closed), or a PR is blocked on something only the user can
decide (see **Hard stops**).

## Base branches other than `main`

A PR may target `stable/X.Y` (a fix during a beta) or be a merge-down PR `stable/X.Y` -> `main`
(`docs/beta-channel.md`; its head is `merge-down/X.Y-to-<main|X.Z>`, cut from the stable branch, so the
update-branch and conflict steps below act on that branch and never on `stable/X.Y`). The commands below that
compare with the base use `$BASE` / `origin/$BASE`: set it for each PR, and again in each new shell, with
`BASE=$(gh pr view <N> --json baseRefName --jq .baseRefName)`. Never put a literal `main` in its place: on a
`stable/X.Y` PR that compares against, or merges in, the wrong branch. Both kinds of PR land as a merge commit, through
the base branch's merge queue when the base has one (`main` does, and so does a `stable/X.Y` whose
ruleset has the `merge_queue` rule; Step 1.3 reads which), otherwise with `gh pr merge <N> --merge`
(Step 3). A merge-down PR is **never squashed**:
refuse `--squash` and `--rebase` on it, and when
`update-branch` is needed use the merge-based one. Version-file conflicts in it follow the
Merge down rule in `.claude/commands/bump-release.md`.

## Step 0 — Resolve the PR list

```bash
gh pr list --state open --json number,title,author,headRefName,headRepositoryOwner,isDraft,labels \
  --jq '.[] | "\(.number) \(.title) | \(.author.login) \(.headRepositoryOwner.login):\(.headRefName) draft=\(.isDraft) labels=\([.labels[].name]|join(","))"'
```

Expand ranges (`257-259` -> 257 258 259). Skip numbers that are not open PRs and say so. Record
for each PR: author, head owner/branch, whether it is a **fork PR** (head owner != `open-astro`),
whether it is a draft, and whether it carries the `safe-to-review` label.

**Validate every contributor-controlled string before it touches a shell command.** Branch
names and fork owners come from the PR author and can contain anything git allows. Refuse (hard
stop for that PR) any `headRefName` that does not match `^[A-Za-z0-9][A-Za-z0-9._/-]*$` **and**
contain no `..` (check both: the regex alone lets `foo..bar` through), and any
`headRepositoryOwner.login` that does not match `^[A-Za-z0-9](?:-?[A-Za-z0-9])*$`
(GitHub login rules: alphanumerics with single inner hyphens only, so no leading, trailing or
consecutive hyphen, and an owner can never become a bare `-x` argument). No leading `-`, no whitespace, no quotes, no path traversal, and
always double-quote them when interpolated (`"$BRANCH"`, `"$OWNER"`), never bare `<branch>`.
PR numbers must match `^[0-9]+$`. Never `eval` or build a command from a PR title or body.

Print the queue once, then work it top to bottom.

## Step 1 — Per PR: make sure the bot is actually going to run

The review bot (`.github/workflows/claude-review.yml`) posts a comment as the GitHub Actions
bot, ending in `✅ Approved` or `⚠️ Issues found`. `gh pr view --json comments` reports that
author as `github-actions` while the REST API reports `github-actions[bot]`, so match both. It only runs when:

- the branch is in this repository, **or** the PR author has write access (fork PRs too), **or** the
  PR carries the `safe-to-review` label, and
- for pushes the author makes themselves, the author has write access or is in
  `allowed_non_write_users`, and
- the PR is not a draft: a draft's runs are skipped, and marking it ready (`ready_for_review`)
  starts its first review.

A draft in the list is marked ready first, `gh pr ready <N>`, since running this skill on it is the
request to review and merge it. That starts a review on the same head, so still run Steps 1.1 to
1.3 as usual (a fork draft still needs `safe-to-review`, or the `ready_for_review` run is skipped
too) and skip only the Step 1.4 pre-check, as when Step 1.1 has acted.

Checks to make before waiting on anything:

1. **`review` check skipped / no verdict comment and no `safe-to-review` label** (a draft marked ready
   first, as above) -> add the label
   via REST (`gh pr edit --add-label` can choke on a GraphQL projects warning):
   ```bash
   gh api -X POST repos/open-astro/AlpacaBridge/issues/<N>/labels -f 'labels[]=safe-to-review'
   ```
   The `labeled` event starts a fresh review immediately.
2. **`review` check failed in ~15 s with "Actor does not have write permissions"** -> the author's
   own push could not run the bot. Remove and re-add the label via REST to re-run it as the
   maintainer:
   ```bash
   gh api -X DELETE repos/open-astro/AlpacaBridge/issues/<N>/labels/safe-to-review
   gh api -X POST   repos/open-astro/AlpacaBridge/issues/<N>/labels -f 'labels[]=safe-to-review'
   ```
3. **Branch is behind its base.** First check whether the base lands PRs through a merge queue:
   ```bash
   BASE=$(gh pr view <N> --json baseRefName --jq .baseRefName)
   QUEUE=$(gh api "repos/open-astro/AlpacaBridge/rules/branches/$BASE" --jq '[.[].type] | index("merge_queue") != null')
   ```
   **`QUEUE=true`: being behind is not a reason to act.** The queue tests the
   PR merged with the current base itself (`ci-gates`, "Merge queue"), so never `update-branch`
   or merge the base in: it only re-runs CI and the bot. Act only on a real conflict
   (`gh pr view <N> --json mergeable --jq .mergeable` is `CONFLICTING`): resolve it locally as
   the `CONFLICTING` case at the end of this step says, then go to Step 2.
   **`QUEUE=false`** (a base with no queue): branch protection is strict, so a
   branch whose `gh api "repos/open-astro/AlpacaBridge/compare/$BASE...$OWNER:$BRANCH" --jq .behind_by`
   is non-zero (`$OWNER`/`$BRANCH` validated in Step 0) must be updated before it can merge, and
   updating re-runs CI + the bot. Do this **now** rather than after the verdict so you do not pay
   for two bot rounds:
   ```bash
   gh api -X PUT repos/open-astro/AlpacaBridge/pulls/<N>/update-branch
   ```
   **Check the result before polling for a verdict**: `update-branch` returns HTTP 422 on a
   merge conflict, and a chain that ignores that then waits out the full poll budget for a verdict
   that never comes (PRs #270 and #272 both stalled this way on 2026-09-10). GitHub recomputes
   mergeability asynchronously, so the first read after the call is usually `UNKNOWN`; poll
   until it settles and treat a timeout as a conflict, never as "fine":
   ```bash
   for i in $(seq 1 12); do   # up to 2 min
     m=$(gh pr view <N> --json mergeable --jq .mergeable)   # MERGEABLE | CONFLICTING | UNKNOWN
     [ "$m" != "UNKNOWN" ] && break; sleep 10
   done
   echo "$m"
   ```
   `CONFLICTING` (or still `UNKNOWN` after the loop) -> resolve locally on the head branch now
   (Step 3 mechanics: fetch the fork and `origin`, `git merge "origin/$BASE"`, keep both sides when two PRs
   added adjacent CI jobs or gates, validate syntax, push), then poll. `MERGEABLE` -> Step 2.
   It is fine to update while a review is still in flight: the run on the old head is cancelled
   and a fresh one starts on the merged head, so nothing is lost.
4. **Verdict already present for the current head SHA** -> skip the wait and go straight to Step 3.
   "Belongs to the current head" is the same rule as the Step 2 poll, so run **one pass** of that
   block with `BUDGET=0` (the loop checks before it sleeps, so `BUDGET=0` is exactly one check):
   a `review` check-run on the head SHA completed, none still queued or running, and the newest
   bot verdict updated after that run started. Commit dates are never used: a committer date is
   local commit time, so a verdict on the previous head can be newer than it. Exit codes: `0`
   prints the verdict (Step 3); `2` or `3` are the Step 3 "no verdict" cases; `1` from a
   `BUDGET=0` pass only means **no verdict yet** (the normal state right after a push): go to
   Step 2. It is not a timeout and does not count toward the "two consecutive timeouts" hard stop.
   **Skip this check if Step 1.1, 1.2 or 1.3 just acted**: a relabel or update-branch re-triggers
   the bot on the same head, and for a few seconds the only check-run is the old one, which the
   pre-check would report as skipped, failed or cancelled. Go straight to Step 2, whose first
   look comes after one tick.

## Step 2 — Poll for the verdict (3-minute cadence, background)

Never foreground-sleep. Run this with `run_in_background` and a 95-minute deadline (the review job first
waits up to 45 minutes for CI's build and test jobs, then reviews):

```bash
PR=<N>; TICK=${TICK:-180}; DEADLINE=$(( $(date +%s) + ${BUDGET:-5700} ))
# A re-trigger on the same head (relabel, update-branch) takes a few seconds to show a
# new check-run; a first look inside that window classifies the OLD run as final. So a
# real poll sleeps one tick before it looks. BUDGET=0 is the one-pass pre-check, which
# is only valid when nothing was just re-triggered, and looks at once.
if [ "${BUDGET:-5700}" -gt 0 ]; then sleep "$TICK"; fi
while :; do
  # Bind the verdict to the review check-run on the head SHA (filter=all so a later
  # cancelled attempt cannot hide the finished one). Everything is fetched with
  # --paginate: unpaginated, both endpoints return only the 30 oldest items.
  SHA=$(gh api "repos/open-astro/AlpacaBridge/pulls/$PR" --jq .head.sha)
  if [ "$SHA" != "${LAST_SHA:-}" ]; then CANCELLED_SEEN=0; LAST_SHA=$SHA; fi   # new head, new latch
  RUNS=$(gh api --paginate "repos/open-astro/AlpacaBridge/commits/$SHA/check-runs?per_page=100&filter=all" | jq -s 'map(.check_runs[]) | map(select(.name == "review"))')
  # Newest finished run that was not cancelled or skipped. A failed run still counts:
  # the assert step can fail after the post step published the verdict, and nothing
  # re-runs a failed run on its own, so it must be reported, not waited out.
  DONE=$(jq -r '[.[] | select(.status == "completed" and (.conclusion | IN("cancelled","skipped") | not))] | max_by(.started_at) | select(. != null) | "\(.started_at) \(.conclusion) \(.id) \(.html_url)"' <<<"$RUNS")
  RUN_STARTED=${DONE%% *}; RUN_STATE=${DONE#* }; RUN_ID=$(cut -d' ' -f2 <<<"$RUN_STATE")
  PENDING=$(jq -r '[.[] | select(.status == "queued" or .status == "in_progress")] | length' <<<"$RUNS")
  SKIPPED=$(jq -r '[.[] | select(.conclusion == "skipped")] | length' <<<"$RUNS")
  CANCELLED=$(jq -r '[.[] | select(.conclusion == "cancelled")] | length' <<<"$RUNS")
  # REST, not `gh pr view --json comments`: only REST exposes updated_at. The author
  # pattern is the workflow's own assert-step pattern. `select(. != null)` matters: with
  # no verdict yet, `last` is null and would otherwise print the literal "null".
  LAST=$(gh api --paginate "repos/open-astro/AlpacaBridge/issues/$PR/comments?per_page=100" | jq -r -s 'add // [] | [.[] | select((.user.login | test("^(claude|github-actions)(\\[bot\\])?$")) and (.body | test("✅ Approved|⚠️ Issues found")))] | last | select(. != null) | "\(.updated_at) \(.body)"')
  if [ -n "$RUN_STARTED" ] && [ "$PENDING" = 0 ] && [ -n "$LAST" ] \
     && [ "$(date -u -d "${LAST%% *}" +%s)" -ge "$(date -u -d "$RUN_STARTED" +%s)" ]; then
    printf '%s\n' "${LAST#* }"; exit 0
  fi
  if [ -n "$RUN_STARTED" ] && [ "$PENDING" = 0 ]; then
    # Finished, nothing pending, no verdict for this head. Never wait out the budget for it.
    # The review job waits for CI's build and test jobs first and fails before the
    # agent runs when one is red; its error annotation starts with "CI ". That is a CI
    # failure to fix and push, not a broken review workflow.
    # One retry: a transient API error would otherwise turn a CI-red run into exit 3.
    CI_RED=$( { gh api "repos/open-astro/AlpacaBridge/check-runs/$RUN_ID/annotations" --jq '.[].message' \
                || { sleep 5; gh api "repos/open-astro/AlpacaBridge/check-runs/$RUN_ID/annotations" --jq '.[].message'; }; } \
              2>/dev/null | grep -m1 -E '^CI (is red|finished|did not finish)')
    case "$CI_RED" in
      "CI did not finish"*)
        # Nothing to fix: CI is waiting for approval (fork PR) or a runner. Approve or wait,
        # then re-run the review with the relabel trick (Step 1.2).
        echo "CI NOT FINISHED for head $SHA, review timed out waiting: $CI_RED" >&2; exit 5 ;;
      ?*)
        echo "CI RED for head $SHA, review skipped: $CI_RED" >&2; exit 4 ;;
    esac
    case "$RUN_STATE" in
      success*)
        # The PR edits the review workflow and the action skipped it (the assert step
        # passes it). Hand back for eyeball review; this is a hard stop, never a merge.
        if gh pr diff "$PR" --name-only | grep -qxF ".github/workflows/claude-review.yml"; then
          echo "NO VERDICT for head $SHA: this PR edits the review workflow and the action skipped it. Hard stop: review it by eye." >&2; exit 2
        fi
        # Green run, ordinary PR, no verdict: the agent wrote its verdict to chat instead of
        # review-comment.md (the PR #209 failure). Nothing re-runs it; report, do not wait.
        echo "REVIEW RUN succeeded for head $SHA but published no verdict: ${RUN_STATE#* }" >&2; exit 3 ;;
      *)
        echo "REVIEW RUN ENDED ${RUN_STATE%% *} for head $SHA with no verdict: ${RUN_STATE#* }" >&2; exit 3 ;;
    esac
  fi
  # Only skipped runs and nothing pending: the job's gate skipped it (a draft, a fork
  # push without the label, or an author outside allowed_non_write_users). A cancelled run
  # beside the skipped one means a labelled run existed and was re-triggered mid-poll;
  # that is the two-look cancelled case below, not a skip. Step 1.1/1.2.
  if [ -z "$RUN_STARTED" ] && [ "$PENDING" = 0 ] && [ "$SKIPPED" != 0 ] && [ "$CANCELLED" = 0 ]; then
    echo "REVIEW SKIPPED for head $SHA: no run to wait for. Mark a draft ready, or apply or re-apply safe-to-review (Step 1)." >&2; exit 3
  fi
  # Only cancelled runs: a superseding trigger never came. A relabel issued mid-poll
  # cancels the in-flight run a few seconds before its replacement appears, so this
  # state has to hold on two consecutive looks before it is reported.
  if [ -z "$RUN_STARTED" ] && [ "$PENDING" = 0 ] && [ "$CANCELLED" != 0 ]; then
    if [ "${CANCELLED_SEEN:-0}" = 1 ]; then
      echo "REVIEW CANCELLED for head $SHA and nothing replaced it: re-trigger with the relabel trick." >&2; exit 3
    fi
    CANCELLED_SEEN=1
  else
    CANCELLED_SEEN=0
  fi
  [ "$(date +%s)" -ge "$DEADLINE" ] && break
  sleep "$TICK"
done
echo "NO VERDICT for head ${SHA:-?} after $(( ${BUDGET:-5700} / 60 )) min (review runs pending: ${PENDING:-?}, newest finished: ${RUN_STATE:-none})" >&2; exit 1
```

Exit codes: `0` = verdict on stdout. `1` = no verdict within the budget (with `BUDGET=0`, just
"not yet"). `2` = the action skipped a workflow-editing PR (hard stop). `3` = no run will
produce a verdict for this head (the newest run failed, succeeded without publishing one, or
the job was skipped or every run was cancelled); the message says which and carries the run URL where there is one.
`4` = CI red, review skipped: the review job waits for CI's build and test jobs and fails before
the agent runs when one is red, or when one of them never reported because it was renamed in
`ci.yml` (its error annotation starts with `CI is red` or `CI finished`). A job someone cancelled
by hand reads as red too: re-run that current-head CI run (`gh run rerun <run-id> --failed`)
instead of changing code, then re-run the review with the relabel trick from Step 1.2, because
the failed review run stays the newest one. `5` = CI did not finish within the wait step's 45
minutes (a fork PR whose CI waits for a maintainer's approval, or a long arm64 queue): nothing
is red and nothing is fixed. Approve or wait for CI, then re-run the review with the relabel trick. Every
non-zero exit prints nothing on stdout, so a chained `poll && merge` never reaches the merge.
`date -d` is GNU; the skills run on the Linux dev VM.

When several PRs are queued, poll them all in one background loop and act on whichever verdict
lands first, but **merge strictly in ascending number order**: with `QUEUE=true` that is the order
they enter the merge queue, and with `QUEUE=false` it keeps the update-branch dance predictable.

On exit `3`, or a timeout: open the run URL (or `gh run list --workflow=claude-review.yml
--limit 5`) and read the failing job. Known stalls: the workflow triggers only on `opened`, `synchronize`, `labeled` and `ready_for_review` (closing and
reopening the PR does NOT re-run it), so a stuck or cancelled run is restarted with the
remove-and-re-add `safe-to-review` label trick from Step 1.2, which also covers the permission
skip. Do not restart the poll blindly.

While waiting, watch CI too (`gh pr checks <N>`). A red CI check gets fixed and pushed in the same
batch as the bot findings, not on its own. With a red build or test job there are no bot
findings: the review waits for those jobs and skips (exit `4`), so fix CI and push.

## Step 3 — Act on the verdict

Read the newest bot comment in full. A poll that exited without a verdict has no comment to act
on and never merges: exit `2` (workflow-editing PR skipped by the action) is a **Hard stop**;
exit `3` (review run failed) means read the run log, apply the relabel trick from Step 1.2 if it
is the permission skip, and otherwise treat it as a broken workflow (**Hard stop** after two);
exit `4` (CI red, review skipped) is a fix round with CI's failure as the only Defect: fix it,
push, poll; exit `5` (CI did not finish) is a wait: approve or wait for CI, relabel, poll.
Neither counts toward the broken-workflow hard stop.

### `⚠️ Issues found`

The bot's comment has three sections (`claude-review.yml` prompt): **Defects**, which are what made
the verdict a rejection, **Notes**, which never block, and **Decision records**, one verdict line
per rule in scope (a `defect` line is repeated under Defects). Fix **every Defect** on this PR, in this
PR, in **one batched push** (one commit per Defect, see "Prove it before you push" below); do not
defer a Defect to a follow-up issue and do not decline one as low priority unless the user says
so. Handle the **Notes** by the classification rules in the `✅ Approved` section below: a
mechanical note goes into the same round's push, a judgment note or one
the bot marks "out of scope, open an issue" goes to the wrap-up and is never pushed. A note is
never a reason for a second push. Each push restarts a full fresh review (PR #99 took 46 rounds
when pushes trickled; PR #282 reached 29 commits when notes were fixed as if they were defects).

**Before writing a line**, fetch the fork head: contributors watch the same bot and often push
their own fix for the same finding within minutes (PR #258 did this twice in one session).
If their head already moved past the reviewed SHA, read their diff first; if it addresses the
finding, adopt it (reset your local branch to their head) and just poll again.

### Prove it before you push (test-first, per finding)

Run `git fetch --prune origin` before anything below: every `origin/$BASE` in this section is
only as fresh as the last fetch, and a loop that merges PRs back to back makes it stale within
the run. A stale `origin/$BASE` moves the merge base backwards, and
`git-clang-format` then reports lines merged from the base that the PR never touched, a false
hard block.

The bot is the second pair of eyes, not the test suite. PR #281 (2026-09-10) took six rounds
because two of my "fixes" were pushed unproven: a regex that silently dropped 66 of 83 matches,
and a `--find-renames` flag that changed nothing. Both would have failed a 30-second probe.
For **every** Defect, in this order:

1. **Reproduce the claim.** Re-read the bot's exact statement and make it observable before
   changing anything: run the failing input through the current code, count the matches, run
   the script against the real file, or write the unit test and watch it fail. If it cannot be
   reproduced, that is the finding to answer (hard stop or a wrong-claim note in the commit
   message), not a reason to change code on faith.
2. **Fix, then re-run the same probe.** Red, then green, with the same input. A fix that was
   never red is not proven.
3. **Ship the probe with the fix** whenever it can live in the repo: a Catch2 case for driver
   code (the SynScan `Name` test over the fake handset, PR #281), a self-check inside a script,
   or a synthetic-repo check described in the commit message when the probe cannot be committed
   (`git init` in a temp dir, one rename, run the script).
4. **Fix the structure before adding guards.** When a finding exposes brittle structure, fix
   the cause first, inside the PR's own files (in `check_docs_drift.py` the cause was matching
   spans across a fenced block; stripping fences fixed it). Keep a guard only when it catches
   something distinct from the structural fix, and say so in its comment (the parity check and
   count floor there guard against a stray backtick and a broken matcher, which fence-stripping
   does not cover). Never widen to files the PR does not touch.
5. **Run the exact CI gate for what changed**, not the whole pre-flight and not nothing. Use
   the same invocation and pass criterion as `scripts/ci_preflight.sh`, which mirrors
   `.github/workflows/ci.yml`:
   - C/C++: `git-clang-format --commit "$(git merge-base "origin/$BASE" HEAD)" --diff --extensions c,cc,cpp,cxx,h,hh,hpp,hxx`
     is green only when it prints exactly `clang-format did not modify any files` or
     `no modified files to format` (the exit code is not the signal). Never omit
     `--extensions`: the default list includes `js`, and `AlpacaHTTP/web/app.js` is tracked.
     Base on `origin/$BASE` deliberately: the pre-flight defaults to the local `main`
     (`PREFLIGHT_BASE`), which is stale in a long session and the wrong base for a `stable/X.Y` PR;
     `PREFLIGHT_BASE="origin/$BASE"` makes the two agree.
   - `scripts/*.py`: run the script itself against the real repo, plus its own probe.
   - docs / skill / changelog fragment (and every branch, since CI runs these on every PR regardless of
     what changed): `python3 scripts/check_docs_drift.py --self-test && python3 scripts/check_docs_drift.py`,
     `python3 .github/scripts/check-unicode.py --self-test && python3 .github/scripts/check-unicode.py`,
     `python3 scripts/check_stress_registration.py --self-test && python3 scripts/check_stress_registration.py`
     (the self-test first, as `ci_preflight.sh` and CI both run it),
     `python3 scripts/check_connect_error_hook.py --self-test && python3 scripts/check_connect_error_hook.py`
     (the self-test first, same as the stress-registration gate),
     `python3 scripts/check_layering.py --self-test && python3 scripts/check_layering.py`
     (self-test first; vendor-include baseline for AlpacaHTTP and the catalog), and on a PR also
     `python3 scripts/check_conformu_reports.py --self-test && python3 scripts/check_conformu_reports.py "origin/$BASE"`
     (CI passes `origin/$GITHUB_BASE_REF`;
     the pre-flight passes the merge base, which differs only when `origin/$BASE` has moved
     ahead). The exit code is the signal
     (each prints its own wording, `Docs drift check OK.`, `Unicode scan OK -- ...`, and so on).
   - shell: `shellcheck <file>`. Workflows: `zizmor --offline .github/workflows/`, resolving
     the binary the way `ensure_zizmor()` in `ci_preflight.sh` does: `command -v zizmor` if
     present, else the pinned copy at
     `${XDG_CACHE_HOME:-$HOME/.cache}/alpacabridge-preflight/zizmor-<ZIZMOR_VER>` (the
     pre-flight downloads it on first use).
   - driver code: rebuild with the vendor compiled in **into a build directory of its own**,
     then run the tagged suite:
     `cmake -S AlpacaCore -B AlpacaCore/build-vendors -DALPACACORE_ENABLE_ALL_VENDORS=ON && cmake --build AlpacaCore/build-vendors --target alpacacore_tests`
     then `AlpacaCore/build-vendors/tests/alpacacore_tests "[vendor][device]"`. `run_all_tests.sh`
     defaults vendors ON, but `ci_preflight.sh` gate 3 runs it as
     `ALPACACORE_ENABLE_ALL_VENDORS=OFF ./run_all_tests.sh`, and a build from that pass compiles
     no driver: the tag filter matches nothing and Catch2 exits non-zero for "no tests ran"
     (probed: rc 2), a failure that says nothing about the driver. The separate directory is what
     makes the `-D` sufficient: CMake seeds `CMAKE_CXX_FLAGS` from `CXXFLAGS` on the FIRST
     configure and then caches it, so reconfiguring a directory the sanitized pass built would
     keep `-fsanitize=address,undefined` from that cache and handed you a sanitized binary no
     matter what you passed on the command line.
     After a full pre-flight (`PREFLIGHT_FULL=1`), `AlpacaHTTP/build` (the one tree `run_all_tests.sh` builds
     since #1251; the core binary is `AlpacaHTTP/build/AlpacaCore/tests/alpacacore_tests`, and
     `AlpacaCore/build` is deleted, not built) holds the ASan+UBSan vendors-OFF binary
     rather than gate 4's vendors-ON one -- since #588 the sanitized pass is the last of the
     three `run_all_tests.sh` invocations (the `sanitizers` section of `ci_preflight.sh`, after zizmor) and
     `run_all_tests.sh` `rm -rf`s its build tree on entry. `ci_preflight.sh` sets no
     `-e`, so it reaches that pass whether or not an earlier gate failed. (Under
     `RUN_SANITIZERS=0` the pass is skipped and `AlpacaHTTP/build` does still hold gate 4's
     vendors-ON build -- which is exactly why this is not worth reasoning about case by case.)
     Never infer what is in `AlpacaHTTP/build`: build your own.
   `PREFLIGHT_FULL=1 ./scripts/ci_preflight.sh` is for branches that change runtime C++ across
   vendors; the default quick run builds nothing.
5b. **After a rename, grep the old name across the whole tree before pushing.** PR #695
   round 2 renamed `MIN_README_RELATIVE_LINKS` to a dict and pushed with a comment in the
   *other* script still naming the deleted constant; the bot's next round was that one
   Defect. `git grep -n <old name>` must return nothing (or only history) before the push.
   The same goes for a number restated in prose (a floor, a count, a line number): grep
   the digits too, or write the prose without them.
6. **One commit per Defect, one push per round** (this `⚠️ Issues found` path only). Commits
   stay atomic so a wrong one can be reverted alone; the push stays batched because every push
   costs a full review. A cleanup round after an approval is different: its notes are small and
   related, so they go in ONE commit as the `✅ Approved` section says.

Mechanics for a **fork PR** (the usual case for contributor branches):

```bash
# $REMOTE is a local remote name you chose (e.g. `diego`), $BRANCH the validated head name.
git fetch "$REMOTE" "$BRANCH"
git checkout -B "$BRANCH" "$REMOTE/$BRANCH"
# ... apply fixes ...
# Gates then push then poll as ONE background chain (see "Keep looping").
# run_gates is the step 5 gate set for the files this round touched, written
# out as a function so a multi-command set chains like a single one. The
# branch type picks the body, so the block runs as pasted: the five Python
# gates on a docs/skill-only branch, the quick pre-flight (every no-build gate,
# shellcheck, javascript and zizmor included) when code, scripts or workflows
# changed. Add step 5's vendor build to the C++ body when a driver changed;
# CI runs the full build and test set either way, and the review waits for it.
BASE=$(gh pr view <N> --json baseRefName --jq .baseRefName); : "${BASE:?no base branch read}"
if git diff "origin/$BASE...HEAD" --name-only | grep -qE '\.(c|cc|cpp|cxx|h|hh|hpp|hxx|js|sh|yml|yaml)$'; then
  run_gates() { PREFLIGHT_BASE="origin/$BASE" ./scripts/ci_preflight.sh; }
else
  run_gates() { python3 scripts/check_docs_drift.py --self-test && python3 scripts/check_docs_drift.py \
    && python3 .github/scripts/check-unicode.py --self-test && python3 .github/scripts/check-unicode.py \
    && python3 scripts/check_stress_registration.py --self-test && python3 scripts/check_stress_registration.py \
    && python3 scripts/check_connect_error_hook.py --self-test \
    && python3 scripts/check_connect_error_hook.py \
    && python3 scripts/check_layering.py --self-test \
    && python3 scripts/check_layering.py \
    && python3 scripts/check_conformu_reports.py --self-test \
    && python3 scripts/check_conformu_reports.py "origin/$BASE"; }
fi
run_gates > "$LOG" 2>&1 \
  && git fetch "$REMOTE" "$BRANCH" \
  && [ -z "$(git log --oneline "HEAD..$REMOTE/$BRANCH")" ] \
  && git push "$REMOTE" "HEAD:$BRANCH" \
  && <Step 2 poll loop>
```

When the gate set is the pre-flight, its summary lines in `$LOG` are indented (`  [PASS] ...`);
the Python gates each print their own OK line and the exit code is the signal. A red gate is a
hard block ONLY for failures in code this branch touches; see "Keep looping" for the flake rule. A non-empty
`git log HEAD..$REMOTE/$BRANCH` means the contributor pushed meanwhile: read their diff and
rebase or adopt before pushing.

If the fork remote does not exist, add it with the validated owner:
`git remote add "$REMOTE" "https://github.com/$OWNER/AlpacaBridge.git"`.
If the contributor already pushed an equivalent fix while you were working, **adopt theirs** and
drop your duplicate instead of force-pushing. Never force-push a contributor's branch. Adopting
is not a rubber stamp: read their **entire** diff against the previously reviewed head (not
just the hunk that addresses the finding) and confirm it contains nothing beyond that fix before
resetting onto it; anything unrelated goes back to the bot as a normal push and review round.

For an `open-astro` branch, the same flow against `origin`.

Commit message: verb-first title under 70 chars, body explaining what the bot found and how it was
fixed, then the attribution trailer from the session. After pushing, go back to Step 1 (the push
may need the relabel trick again if it lands as the contributor) and Step 2.

**Never post PR comments replying to the bot.** A finding is either a change to the code, skill
or docs (push it), or, if it is clearly wrong and nothing can be changed to satisfy it, a hard
stop for the user to rule on. Explanations belong in the commit message, not in the PR thread.
Keep a running tally of rounds per PR and report it in the wrap-up.

### `✅ Approved`

**At most one cleanup round, then merge.** Approvals usually carry Notes. Leaving them is how
leftovers accumulate (nine PRs on 2026-09-10 left six: dead includes, a regex edge case, a
missing rename flag, an untested name suffix); chasing them is how PR #282 reached 29 commits.
Handle them like this:

1. Classify each note. **Mechanical** = a change a reviewer would accept without discussion and
   that stays inside the PR's files and purpose: unused include, missing test for a string the
   PR added, regex edge case, a missing `--find-renames`, a comment fix. **Judgment** = changes a
   default or behaviour, widens scope, needs hardware, or contradicts the PR author's stated
   intent. Judgment notes are listed in the wrap-up for the user, never pushed.
2. Fix **all** mechanical notes in ONE commit, push once, poll again.
3. Merge on the next verdict that has no Defects, whatever Notes it carries, and list those
   Notes in the wrap-up. **Hard cap: 1 cleanup round per PR.** PR #99 (2026-07-01) took 46
   rounds because post-approval pushes were unbounded and trickled one nit at a time, and
   PR #282 showed that every cleanup push is fresh review surface; one round collects the
   mechanical notes, the merge closes the loop.
4. `⚠️ Issues found` on a cleanup round is handled like any other round: fix, push, poll.
   Counting against the cap is mechanical: a round whose Defects section is non-empty does
   **not** count (it is a fix round, not a cleanup round). A rejection that carries only Notes
   cannot happen under the prompt (the sign-off is derived from Defects); if a misbehaving bot
   produces one, it counts as one cleanup round.
5. If the approval has **no** mechanical notes, skip straight to the merge below.

Then set `QUEUE` (the Step 1.3 command; set it again here, because a loop that went straight from
Step 1.4 to this step never ran Step 1.3) and read the merge state:

```bash
BASE=$(gh pr view <N> --json baseRefName --jq .baseRefName)
QUEUE=$(gh api "repos/open-astro/AlpacaBridge/rules/branches/$BASE" --jq '[.[].type] | index("merge_queue") != null')
gh pr view <N> --json isDraft,mergeable,mergeStateStatus --jq '"draft=\(.isDraft) mergeable=\(.mergeable) state=\(.mergeStateStatus)"'
```

- `draft=true` (a PR converted back to draft after its review) -> `gh pr ready <N>`, which starts a new
  review of the same head: go back to Step 2 (neither merge path accepts a draft).
- `state=BEHIND` with `QUEUE=false` -> `update-branch` (Step 1.3) and go
  back to Step 2; the merge commit re-runs the bot. With `QUEUE=true`, `BEHIND` is
  not a blocker: merge.
- `state=BLOCKED` with checks still running -> wait for `gh pr checks <N> --watch`, then merge. An
  `enqueuePullRequest` error while a required check is still pending means the same: wait, then retry.
- otherwise merge. With `QUEUE=false`:
  ```bash
  gh pr merge <N> --merge
  ```
  (merge commit, not squash, matching the repo history and the queue's merge method); it merges at
  once, so confirm `state=MERGED`. **With `QUEUE=true`, add the PR to the merge
  queue** with the GraphQL mutation, pinned to the head the bot approved:
  ```bash
  read -r ID HEAD < <(gh pr view <N> --json id,headRefOid --jq '"\(.id) \(.headRefOid)"')
  # The one-pass Step 2 check prints the verdict only when it belongs to the head now,
  # and exits 0 for an Issues-found verdict too, so the approval is checked on its last
  # line. HEAD is read first, so a push between the two fails one of them. poll.sh is
  # the Step 2 block saved with this PR's number in its first line.
  V=$(mktemp)
  BUDGET=0 bash poll.sh > "$V" \
    && [ "$(sed -e 's/[[:space:]]*$//' "$V" | grep -v '^$' | tail -n 1)" = "✅ Approved" ] \
    && gh api graphql -f query='mutation($id:ID!,$sha:GitObjectID!){enqueuePullRequest(input:{pullRequestId:$id,expectedHeadOid:$sha}){mergeQueueEntry{position state}}}' \
    -f id="$ID" -f sha="$HEAD" --jq .data.enqueuePullRequest.mergeQueueEntry
  ```
  Not `gh pr merge`: with the queue required, gh turns on auto-merge instead of queueing, and this
  repository has auto-merge off, so it fails with "Auto merge is not allowed for this repository"
  (PR #1961). Do not turn auto-merge on to get around it: an auto-merge PR can land before the
  review verdict. The pre-check requires an approval on `HEAD` itself (a push after the approval
  leaves `HEAD` with no verdict, or with that push's own, which may reject it), and
  `expectedHeadOid` makes the call fail if a push moved the head after `HEAD` was read. Never pass `--admin` to `gh pr merge`: it bypasses the queue. The queue then runs
  `ci.yml` on the merged commit, including `sanitizers-tsan` and `package-deb`, which a PR into
  `main` skips. Wait in the background until the PR merges or leaves the queue:
  ```bash
  PR=<N>; SINCE=$(date -u +%Y-%m-%dT%H:%M:%SZ)
  for i in $(seq 1 150); do   # up to 75 min: the queue runs the full ci.yml
    R=$(gh api graphql -F n="$PR" -f query='query($n:Int!){repository(owner:"open-astro",name:"AlpacaBridge"){pullRequest(number:$n){state isInMergeQueue autoMergeRequest{enabledAt} timelineItems(last:1,itemTypes:[REMOVED_FROM_MERGE_QUEUE_EVENT]){nodes{... on RemovedFromMergeQueueEvent{reason createdAt}}}}}}' \
      --jq '.data.repository.pullRequest | "\(.state) \(.isInMergeQueue) \(.autoMergeRequest != null) \(.timelineItems.nodes[0].createdAt // "-") \(.timelineItems.nodes[0].reason // "-")"')
    read -r ST INQ AUTO AT REASON <<<"$R"
    [ "$ST" = MERGED ] && { echo "merged"; exit 0; }
    # Out of the queue with no auto-merge waiting, or removed since this wait began
    # (a removal that leaves auto-merge on would otherwise wait out the budget).
    if [ "$ST $INQ" = "OPEN false" ] && { [ "$AUTO" = false ] || { [ "$AT" != - ] && ! [[ "$AT" < "$SINCE" ]]; }; }; then
      echo "left the merge queue: $REASON" >&2; exit 6
    fi
    sleep 30
  done; echo "still queued after 75 min: $R" >&2; exit 1
  ```
  Exit `6` means the queue removed the PR: read the failed run
  (`gh run list --workflow=ci.yml --event=merge_group --limit 10`; its branch is
  `gh-readonly-queue/<base>/pr-<N>-<sha>`). A failure on the merged commit, typically
  `sanitizers-tsan` or `package-deb`, is fixed on the head branch like any CI failure: run the step 5
  gates, push, poll for the fresh verdict, queue it again. A job that failed in code the PR does not
  touch gets the flake treatment under "Keep looping" before you queue it again. A conflict with a PR
  that merged ahead of it (`CONFLICTING`) is resolved as in Step 1.3.
  The repo has `delete_branch_on_merge` enabled (2026-09-10), so an `origin` head branch is
  deleted by GitHub on merge; verify with `git fetch --prune origin && git branch -r`. A fork
  head branch belongs to the contributor and is never deleted from here.

Because the user invoked `/pr-checker` with the instruction to merge once the bot is clean, that
invocation **is** the merge authorization for every PR in the list. Do not ask again per PR.
This is the maintainer's deliberate policy for this repository (stated 2026-09-09 when the skill
was commissioned: "merge and close once the bot says there are no outstanding issues"), not a
convenience default: the review bot plus the full CI matrix is the review gate, and the
maintainer runs this skill themself, interactively, so a human is in the loop at invocation time
and can interrupt at any round. The guardrails that keep it safe are the ones above: every fork
input validated, every finding fixed in-PR rather than waived, every adopted contributor diff
read in full, and the **Hard stops** below, which override this authorization.

After a merge with `QUEUE=false`, every remaining PR in the list with the same base is now behind it: run Step 1.3
on the **next** such PR right away so its refresh round starts while you tidy up. With `QUEUE=true` there
is no refresh: move on to the next PR's verdict, and queue it as soon as it is clean, without
waiting for the one ahead of it to land.

**Contributor pushes during the loop are read, not just merged.** Whenever a fork head moves
between the verdict you acted on and the merge, diff it against the last reviewed head
(`git diff <reviewed-sha>..<new-head> --stat` and the hunks) and put a one-line summary per
commit in the wrap-up. The bot re-reviews them, but the maintainer should know what landed
beyond the PR as opened (PR #272 gained an unrelated cppcheck-scoping commit mid-run on
2026-09-10).

## Keep looping: what is NOT a reason to stop

The loop ends only when every PR is merged or a **Hard stop** below applies. In particular:

- **A gate failure in code this branch does not touch** is not a stop. Re-run the failed
  test in isolation 5 times -- against a binary you built for the purpose, NOT whatever is
  sitting in `AlpacaHTTP/build`:
  `cmake -S AlpacaCore -B AlpacaCore/build-isolate -DALPACACORE_ENABLE_ALL_VENDORS=OFF && cmake --build AlpacaCore/build-isolate --target alpacacore_tests`,
  then `AlpacaCore/build-isolate/tests/alpacacore_tests "<test name>"`.
  **Match the vendor set to the test.** The probe needs exactly two properties -- not sanitized,
  and the failing test compiled in -- and building every SDK in the tree to re-run one test for
  five seconds is minutes of rebuild it does not need. `ALPACACORE_ENABLE_ALL_VENDORS` defaults
  **ON** (`AlpacaCore/CMakeLists.txt:22`), so a bare `cmake -S AlpacaCore -B <dir>` builds all of
  them: the `=OFF` above is doing real work and is not redundant. For a vendor-tagged test, add
  `-DALPACACORE_ENABLE_<VENDOR>=ON` for that one vendor -- its tests are guarded by
  `if(TARGET alpacacore_<vendor>)` in `AlpacaCore/tests/CMakeLists.txt`, so with vendors off and
  no `-D` the case is absent and the filter matches nothing (rc 2, as below). If the gate-3 step
  above already built `AlpacaCore/build-vendors` with the vendor you need, run the probe against
  that binary instead of configuring a second tree. Nothing wipes either directory, so the
  configure cost is paid once and later probes are incremental. Since #588 a full
  pre-flight (`PREFLIGHT_FULL=1`) leaves `AlpacaHTTP/build` holding the ASan+UBSan, vendors-OFF binary from its last
  pass (see the gate-3 note above), which breaks this probe two ways: a vendor test name matches nothing
  and Catch2 exits rc 2, and -- the quiet one -- a sanitized binary has different timing, so a
  concurrency flake can stop reproducing under it and get waved through as "passes in
  isolation". A separate build directory also keeps the probe from destroying the artifacts of
  the gate that failed. If it passes in isolation and `git diff "origin/$BASE...HEAD" --name-only` shows no
  file that could affect it, it is a flake: re-run the step 5 gate that failed once, push on
  green, and
  record the flake (test name, failure text, pass rate) in the wrap-up for the user. Two
  consecutive flakes on the same test still push if the isolated runs pass. Only a failure in
  code this branch changes, or a test that fails in isolation every time, blocks the push.
- **A docs/skill-only branch** (no `.cpp`/`.h`/`.js`/`.sh`/workflow changes; check with
  `git diff "origin/$BASE...HEAD" --name-only`) does not need even the quick `ci_preflight.sh`: it has
  nothing for the build and test gates to check, and CI runs them on the PR anyway. Its step 5 gates
  are the five Python checks (docs drift, unicode, stress registration, connect-error
  hook, ConformU reports).
  Run those, commit, push, poll.
- **A bot round with new findings** is the normal case, not a reason to report back. Fix,
  run the step 5 gates, push, poll, repeat. Report only in the wrap-up, or when a hard stop is hit.
- **Waiting is never a stopping point.** Every wait (step 5 gates, verdict poll, CI checks,
  update-branch) runs as ONE background chain that continues into the next action on its own:
  `run_gates && push && poll` for a fix round, `update-branch && poll && merge` for a refresh
  (`QUEUE=false` only), and `poll && enqueue && wait-for-queue` with `QUEUE=true`.
  Never end the turn with "I'll push when pre-flight finishes"; chain it. Every poll exit
  other than a verdict is non-zero (Step 2), so `poll && merge` cannot merge on an empty
  verdict; a refresh verdict can still carry new Defects, so the merge half gates on the
  printed verdict's **last** line (the prompt defines the sign-off as the last line, and a
  review can quote either string in its body, as reviews of this very rubric do):
  (`poll` = the Step 2 block saved to a file, run as `bash poll.sh`):
  `V=$(mktemp); bash poll.sh > "$V" && [ "$(sed -e 's/[[:space:]]*$//' "$V" | grep -v '^$' | tail -n 1)" = "✅ Approved" ] && <merge>`,
  where `<merge>` is the Step 3 command for the mode: `gh pr merge <N> --merge` with `QUEUE=false`,
  the `enqueuePullRequest` block followed by the queue wait with `QUEUE=true`. That block runs
  `poll.sh` once more: the first run waits for the verdict, the second checks it is still an
  approval of the head being queued, so keep both.
- **A Defect you disagree with** is still fixed or wired into the skill/docs when there is any
  reasonable change that satisfies it. Only a Defect that would require a wrong or unsafe change
  becomes a hard stop. A Note you disagree with is a wrap-up line, not a change.

## Hard stops (the only reasons to hand back to the user)

- A Defect that cannot be reproduced by the "Prove it before you push" step 1 probe, and for
  which no change would satisfy it: quote the finding and the probe, hand back for a ruling.
- The bot rejects (`⚠️ Issues found`) with an empty Defects section. The prompt derives the
  sign-off from Defects, so this is a workflow bug, not a review; quote the comment and hand
  back rather than fixing Notes to satisfy it.

- A PR's head branch name or fork owner fails the Step 0 validation, or a contributor's diff
  contains changes outside the reviewed finding that you cannot vouch for.
- The bot finding requires a product decision (change a default, drop a platform, alter a
  user-facing behaviour) that the PR author did not intend.
- A ConformU report on the branch is failing (a driver PR cannot merge with a red report; see
  `/submit-pr` Step 1).
- Merge conflicts that cannot be resolved without choosing between two contributors' intents.
- The review action skipped a workflow-editing PR (poll exit `2`): hand it back for eyeball
  review. A PR that edits `claude-review.yml` is never merged on an empty verdict.
- The review workflow itself is broken (two consecutive full-budget timeouts, or two failed runs
  that are not exit `4` or `5`, after the relabel tricks) — report the run URL.

State the blocker in one or two sentences, finish every other PR in the list, and say exactly
which PR was left and why.

## Wrap-up

Before the report, prune what the loop created locally: `git checkout main && git pull
--ff-only`, `git worktree remove <path>` for any worktree first (a branch checked out in a
worktree cannot be deleted), then `git branch -d <branch>` for every branch checked out during
the run (`-d` refuses anything unmerged, which is the point).
Confirm `git branch -r` on origin shows no merged head branches left behind.

One table: PR, title, rounds, final verdict, merge SHA (or "left open: reason"). Under it: any
judgment notes left unpushed, any notes from the post-cleanup approval, and any contributor
commits that landed mid-run, one line each.

**Retrospective, one line per PR:** which bot findings were about code pushed earlier in the
same loop (a fix that introduced the next finding), and what probe would have caught each
before the push. If the answer repeats across PRs, the fix belongs in this skill's "Prove it
before you push" list or in the matching shared topic file under `.github/instructions/`, in the same session.

Then a single line naming anything the next session
should know (e.g. an `update-branch` still running on a
PR outside the list). Update memory only if the loop mechanics themselves changed (new bot login,
new label, new stall trick); the per-PR outcome does not belong in memory.
