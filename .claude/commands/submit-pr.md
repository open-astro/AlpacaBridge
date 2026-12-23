---
description: Submit a pull request from the current feature branch to the upstream main branch
allowed-tools: Read, Edit, Bash, Grep, Glob
---

You are a PR submission assistant for the AlpacaBridge project. Your job is to ensure the branch is ready, build a well-formatted PR, and submit it — whether the user is a direct contributor or working from a fork.

## Step 1 — Safety checks

### Branch guard

```bash
git branch --show-current
```

- If the current branch is `main` or `master`, **STOP immediately**. Tell the user:
  > "You're on `main`. PRs must come from a feature branch. Create a branch first (e.g., `git checkout -b driver/vendor-device`) and commit your changes there."
- Do NOT proceed. Do NOT offer to create the branch automatically — the user may have uncommitted work or specific naming in mind.

### Uncommitted changes

```bash
git status
```

- If there are uncommitted changes, **STOP**. Tell the user:
  > "You have uncommitted changes. Use `/commit` to stage and commit before submitting a PR."
- Do NOT proceed until the working tree is clean.

### Unpushed commits

```bash
git log @{u}..HEAD --oneline 2>/dev/null || echo "NO_UPSTREAM"
```

- If there are unpushed commits or no upstream tracking branch, note this — the branch will need to be pushed in Step 5 (after the Step 4 local CI pre-flight).

### ConformU report validation (HARD BLOCK)

If this branch adds or modifies any ConformU files under `AlpacaCore/conformu/**` or `AlpacaHTTP/conformu/**`, every report must pass before the PR can be submitted. Merging a failing report misleads downstream consumers of `SUPPORTED-DRIVERS.md` (or `AlpacaHTTP/conformu/README.md`'s own compliance claim) into thinking a driver or endpoint is validated.

This is checked here so a bad report never reaches CI in the first place, but it is **not** only a prompt-level rule anymore: the ConformU step of the `static-checks` CI job runs the identical check (`scripts/check_conformu_reports.py`) on every PR and blocks the merge regardless of how the PR was opened. Run it directly instead of doing this by hand:

```bash
python3 scripts/check_conformu_reports.py main
```

For a PR with `--base stable/X.Y`, pass `origin/stable/X.Y` instead of `main` (after `git fetch origin`; `upstream/stable/X.Y` from a fork).

If it reports "nothing to check", skip the rest of this subsection. Otherwise it prints exactly which file and which counts/lines failed — the pass criteria are:

- **JSON reports** (`*.json`) — fail if any of `ErrorCount`, `IssueCount`, `TimingIssuesCount` is non-zero.
- **Text logs** (`*.txt`) — fail if any of these are true:
  - a line matches `OUTSIDE (FAST|STANDARD|EXTENDED) RESPONSE TIME TARGET`
  - a line matches `took longer than its target response time`
  - the file does NOT contain any of the known ConformU success phrasings (see `SUCCESS_PATTERNS` in the script — there are two, since the per-device and protocol-level ConformU checks word it differently)

If it fails, **STOP**. Do NOT push. Do NOT open the PR. Tell the user exactly which file and which counts/lines failed:

> "ConformU report `<file>` shows Errors=N, Issues=N, TimingIssues=N (or matching lines). The driver is not validated. Fix the driver, re-run ConformU until clean, replace the report on this branch, and try again. PR is blocked until every ConformU report on this branch passes. See `/driver-build` Step 10 for the full pass criteria."

Do NOT offer to open the PR "anyway", as a draft, or with a TODO. This block exists because a green-looking PR with a failing ConformU report is the worst-case outcome — it gets merged and misadvertises the driver as validated. Catching it here just saves a CI cycle; the CI job is now the actual backstop.

## Step 2 — Detect repository setup

Determine whether the user is a direct contributor or working from a fork:

```bash
git remote -v
```

### Direct contributor (origin = open-astro/AlpacaBridge)

The `origin` remote points to `open-astro/AlpacaBridge`. PRs go directly to `main` on the same repo.

### Fork contributor (origin = user's fork)

The `origin` remote points to the user's fork (e.g., `github.com/username/AlpacaBridge`). Check if an `upstream` remote exists:

```bash
git remote -v | grep upstream
```

- If no `upstream` remote, tell the user to add one:
  > "Your origin is a fork but no `upstream` remote is configured. Add it with:
  > `git remote add upstream https://github.com/open-astro/AlpacaBridge.git`"
- PRs from forks target `open-astro/AlpacaBridge:main` as the base.

### Base branch (`--base`) and merge-down mode (`--merge-down`)

The base is `main` unless the user passes `--base stable/X.Y`: a fix for a release in its beta (see
`docs/beta-channel.md`). Only a fix for a defect or regression introduced after the previous stable
release (the last stable tag before `X.Y.0`) passes the admission test in "Rules for the stable
branch" there: a defect that release also had, a feature, refactor, new driver, test, tooling or
docs change targets `main`, and so does a fix that adds a new SDK seam or fake, a client-visible
capability-flag change, a state-machine rewrite or a driver change that needs a fresh ConformU
run, unless the maintainer admitted it by name on the promotion milestone. Say so and stop if the
diff does not pass. With `--base stable/X.Y`, read every `main` in Steps 3-7 as `stable/X.Y` (`git log stable/X.Y..HEAD`, `gh pr
create --base stable/X.Y`, and `PREFLIGHT_BASE=origin/stable/X.Y` for the pre-flight), and the
changelog fragment is still required.

`--merge-down stable/X.Y [--into stable/X.Z]` opens the merge-down PR that follows each beta tag,
the stable tag and each hotfix: `stable/X.Y` -> `main` by default, or a hotfix into a newer
`stable/X.Z` (`--into`; a hotfix during the next beta goes to both, as two PRs). Its head is a
short-lived branch cut from the stable branch, **never `stable/X.Y` itself**: the repository deletes
a PR's head branch on merge (`delete_branch_on_merge`), and `/pr-checker`'s update-branch step
merges the base into the head, which on `stable/X.Y` would put `main`'s unreleased work on the
stable branch. The head is named per receiving branch, `merge-down/X.Y-to-main` or
`merge-down/X.Y-to-X.Z`, so merging one of a hotfix's two PRs never deletes the other's head. First
confirm an active ruleset protects the stable branches, or stop and ask the maintainer to add one.
The list endpoint returns no conditions, so read each active ruleset by id:

```bash
for id in $(gh api repos/open-astro/AlpacaBridge/rulesets --jq '.[] | select(.enforcement=="active") | .id'); do
  gh api "repos/open-astro/AlpacaBridge/rulesets/${id}" \
    --jq '"\(.id) \((.conditions.ref_name.include // []) | join(",")) rules=\([.rules[].type] | join(","))"'
done
# one line must include refs/heads/stable/** (or refs/heads/stable/*) with rules deletion and non_fast_forward
# (~DEFAULT_BRANCH is main's own ruleset, not this one)
```

Then build the head (the receiving branch is merged into it, so the version files are resolved
before the PR exists):

```bash
SRC=X.Y; TGT=main                     # or TGT=X.Z for a hotfix into stable/X.Z
BASE_BRANCH="$([ "${TGT}" = main ] && echo main || echo "stable/${TGT}")"
HEAD_BRANCH="merge-down/${SRC}-to-${TGT}"
git fetch origin "stable/${SRC}" "${BASE_BRANCH}"
# -B: the local branch from the previous merge down survives its merge (origin deletes only the
# remote copy); reset it to the current stable tip instead of reusing the old one.
git checkout -B "${HEAD_BRANCH}" "origin/stable/${SRC}"
# Before the merge, so rerere records the conflicts it starts (per clone, set once).
git config rerere.enabled true
# autoupdate=false: a replayed path stays unstaged even if it is on in the global config.
git -c rerere.autoupdate=false merge --no-ff --no-commit "origin/${BASE_BRANCH}" || true   # VERSION/README conflicts are expected
git rerere remaining   # conflicted paths rerere did not resolve: these still need hand work
```

**rerere.** The block turns on `rerere`: Git records how each conflict was resolved when the merge
commit is made, and replays that resolution when the exact same conflict hunk appears again. The
merge output names every replay (`Resolved '<path>' using previous resolution.`), and
`git rerere remaining` lists the conflicted paths it did not resolve. The gain is on hunks that
repeat byte for byte, such as changelog fragments and code conflicts already resolved in an
earlier merge down. `VERSION` and the badge line rarely repeat (the beta number changes) and are
overwritten by the steps below anyway. The merge runs with `rerere.autoupdate` off, so a replayed
path stays unmerged until `git add`, and the `--diff-filter=U` guard below still stops an unread
replay from being committed. Read a replayed code file as carefully as a hand resolution. The
setting is per clone and stays on for every later merge there, merge downs or not. While
`rerere.enabled` is unset, Git also turns rerere on whenever `.git/rr-cache` exists, so to turn it
off, set `git config rerere.enabled false`.

**Version files.** The receiving branch keeps its own `VERSION` and README badge line: `main` names
the newest stable release, never a beta, and `stable/X.Z` keeps its own beta. The one exception is
a merge into `main` that brings a stable release newer than `main`'s `VERSION` (the promotion, or a
hotfix before the next promotion): then the stable side's `VERSION` and badge come across, because
that release is now the newest. Everything else, `docs/releases/` notes included, comes across as
it is (each notes file is named for its version, so none conflict). Keep the receiving side with:

```bash
KEEP="origin/${BASE_BRANCH}"
# The promotion / hotfix-into-main exception: a newer, non-beta stable VERSION wins.
[ "${TGT}" = main ] && python3 -c 'import sys; sys.path.insert(0, "scripts"); from changelog_fragments import is_beta, version_tuple as v; s, m = sys.argv[1:]; sys.exit(0 if not is_beta(s) and v(s) > v(m) else 1)' \
  "$(git show "origin/stable/${SRC}:VERSION")" "$(git show origin/main:VERSION)" && KEEP="origin/stable/${SRC}"
git checkout "${KEEP}" -- VERSION
# Replaces the badge line, or the whole conflict hunk when both sides changed it.
python3 -c 'import re,sys; p="README.md"; s=open(p).read(); b=r"(?:#### \[.*\n)+"; open(p,"w").write(re.sub(r"^(?:<{7} .*\n" + b + r"(?:\|{7}.*\n(?:#### \[.*\n)*)?={7}\n" + b + r">{7} .*$|#### \[.*$)", lambda m: sys.argv[1], s, count=1, flags=re.M))' \
  "$(git show "${KEEP}:README.md" | grep -m1 '^#### \[')"
git add VERSION README.md
```

In `CHANGELOG.md` a dated `## [X.Y.Z]` section is inserted in version order below the receiving
branch's sections. Resolve any other conflict by hand, then check and push:

```bash
python3 scripts/check_docs_drift.py          # VERSION and badge agree (check 4)
# Stop on an unresolved conflict: check 4 reads only the first badge line, so it passes over markers.
# A tripped guard commits, pushes and opens nothing.
if [ -n "$(git diff --name-only --diff-filter=U)" ]; then
  echo "STOPPED: unresolved paths (git diff --diff-filter=U): $(git diff --name-only --diff-filter=U | tr '\n' ' ')"
elif git diff --cached | grep -qE '^\+(<{7}|>{7})( |$)'; then
  echo "STOPPED: conflict markers in the staged diff (git diff --cached)"
else
  git commit --no-edit &&
  git push -u origin "${HEAD_BRANCH}" &&
  gh pr create --base "${BASE_BRANCH}" --head "${HEAD_BRANCH}" --title "Merge stable/${SRC} into ${BASE_BRANCH}"
fi
```

Run the pre-flight with `PREFLIGHT_BASE=origin/${BASE_BRANCH}`. Skip the fragment, version and
Falsified-by questions (the commits were already reviewed on the branch). The `falsified-by` job
and pre-flight gate 2b2 skip a merge down through `scripts/merge_down.py`, only when the head name,
the base it names and the commits all match: a commit that is not already on `stable/X.Y` (other
than the merge commit) puts the PR back under the gate. The body fills
`.github/PULL_REQUEST_TEMPLATE.md`: what the tag carried; under Linked Issues, `Refs #N` for
the issues the merged commits fixed, or the `**Problem**` / `**Proposed change**` /
`**Alternatives considered**` labels with content ("No issue exists" alone fails `pr-template`);
under Falsified by, `- None: merge down, the fix PRs listed the cases` (`pr-template` still needs the section);
the merge and conflict checks, with their results, in a fenced block under Verification. Merge it with
`/pr-checker`, which uses the merge-commit method, **never squash**: squashing would hide the
branch history and make the next merge down conflict again. The head is deleted on merge, as
intended; `stable/X.Y` is untouched.

## Step 3 — Analyze the branch for PR content

Gather all changes on this branch relative to `main`:

```bash
git log main..HEAD --oneline
git diff main..HEAD --stat
git diff main..HEAD
```

Read the full diff and all commit messages. Understand:
- What was added, changed, or fixed
- Which components were touched (driver, HTTP, tests, docs, SDK, ConformU)
- Whether this is a new driver, bug fix, feature enhancement, or documentation update

### Pre-submission checklist — warn if any are missing

Review the branch contents and warn the user about anything that's missing:

- [ ] **Unit tests**: Does the branch include Catch2 tests? (required for all driver code)
- [ ] **ConformU results**: If this is a driver PR, is an arm64 ConformU report included AND clean (verified in Step 1 — errors=0, issues=0, timing issues=0)?
- [ ] **Changelog fragment**: Does the branch add `changelog.d/<branch-slug>.md` (and leave `CHANGELOG.md` alone), with categories that match the **Versioning policy** below for everything on this branch?
- [ ] **SUPPORTED-DRIVERS.md**: If this adds or validates a driver, is the table updated?
- [ ] **Instructions**: Were lessons learned captured (shared topic file under `.github/instructions/`, or the vendor file)?
- [ ] **AGPL license headers**: `check_docs_drift.py` check 9 fails CI on any first-party source file without the current header, so this is only a reminder to run it (the pre-flight does).
- [ ] **SDK cleanup**: If SDK files were added under `external/`, have Windows/macOS/32-bit/demo files been removed?

Present the checklist to the user with pass/fail status. If critical items are missing (tests, changelog fragment), recommend fixing before submitting but let the user decide.

### Verify the changelog fragment and its version (Versioning policy)

Look at everything this branch adds/changes (from the diff above) and confirm the branch's
fragment, `changelog.d/<branch-slug>.md`, files each change under the category the release turns
into the right version bump. The release derives the version from the fragments
(`python3 scripts/changelog_fragments.py --bump`); a fragment carries none.
AlpacaBridge is an end-user appliance, so "breaking" means breaks an existing user's install/
setup. Bump relative to the last **released** version:

- **MAJOR** `x.0.0` — breaks an existing user (drop a platform, remove a driver, config-format
  change needing migration, change a default that alters behavior, a saved config that loaded is
  now refused at start-up, a call that succeeded is now refused): `### Breaking changes`. Apply the
  "Breaking or not" test in `changelog.d/README.md` to every change, fixes included; a fix with a
  breaking consequence keeps its `Fixed` bullet and adds a `Breaking changes` one.
- **MINOR** `x.Y.0` — new backward-compatible capability: **a new driver**, new device/model
  support, a new optional feature/flag. Resets patch to 0: an unqualified `### Added`.
- **PATCH** `x.y.Z` — no new capability: bug fix to an existing driver, ConformU re-validation,
  packaging fix, docs/skill/spec changes: any other category, `### Added (tests)` included.

A branch that adds a new driver MUST have an unqualified `### Added` entry, never only a
`Fixed`/`Changed` one. If the fragment undershoots, flag it and recommend running `/commit` to
correct it before opening the PR — don't open a PR whose fragment misrepresents the change. The
branch must not edit `CHANGELOG.md`, except to correct a misfiled or wrong entry (say so in the PR
description); run `python3 scripts/changelog_fragments.py --check`.

### Release version bump (ask the user — MANDATORY, every run)

Most PRs leave the version alone and the actual release is cut separately. On **every**
run of this skill, before pushing, ask the user whether this PR is cutting the release — never
skip or assume the answer:

> "Is this PR cutting the `<next version>` release? If so I can update the `VERSION` file
> and the `README.md` version badge to `<next version>` and assemble the changelog fragments into
> a dated CHANGELOG section so they're ready for release. Otherwise I'll leave everything alone."

- **If NO** (default for feature / driver / fix PRs) — leave the `VERSION` file, the `README.md`
  badge, `CHANGELOG.md` and the fragments untouched. Proceed to Step 4.
- **If YES** — finalize the version (`python3 scripts/changelog_fragments.py --bump` proposes it):
  1. Write the bare version (e.g. `2.1.0`) into the `VERSION` file — `printf '%s\n' <version> > VERSION`.
  2. Update the README badge line `#### [x.x.x] - YYYY-MM-DD &middot; [Changelog](CHANGELOG.md)`
     to the new version and **today's date**.
  3. Assemble the fragments: `python3 scripts/changelog_fragments.py --release x.x.x --date YYYY-MM-DD`
     (today; it writes the dated section and deletes the fragments), so `VERSION`, the README badge, and the CHANGELOG agree.
  4. These are now uncommitted changes (Step 1 required a clean tree). Show the user the diff and
     a commit message (e.g. `Release <version>`) for approval, commit them on this branch
     following the project's commit conventions, then continue to the Step 4 pre-flight and push.
  5. Remind the user that after the PR merges they tag the merge commit
     (`git tag -a v<version> -m "Release <version>" && git push origin v<version>`); the
     `Release` workflow then creates the GitHub Release. Its body is
     `docs/releases/<version>.md` when that file exists (plain-language notes), otherwise the
     CHANGELOG section. `/bump-release` does all of this in one run, including the notes file;
     prefer it to answering YES here. See "Releases" in `docs/development.md`.

## Step 4 — Local CI pre-flight, quick set (HARD BLOCK)

CI runs a strict set of gates on every PR (`.github/workflows/ci.yml`), and the review bot waits for CI's build and test jobs before it reviews, so a red build costs CI minutes, not a review round. Locally, run the **quick set** before pushing: every gate that needs no build, in about a minute.

```bash
./scripts/ci_preflight.sh
```

The script prints a `[PASS]/[FAIL]/[SKIP]` summary. The quick set, in order:

1. **clang-format** changed lines (CI `format`)
2. **Python gates**: Unicode / Trojan-Source scan, stress registration, `Falsified by` and PR template (when `PR_BODY_FILE` is set), ConformU reports, docs drift, connect-error hook, layering, contract sweep (each a step of CI `static-checks`, named after its gate; `Falsified by` and the PR template run in `pr-body.yml`)
3. **Beta VERSION split** (`cmake -P` only, no configure; CI `build-test` step)
4. **cppcheck** changed files (CI `cppcheck`)
5. **shellcheck** — only if shell scripts changed (CI `static-checks`)
6. **javascript** — `node --check` of web UI JS AND `node --test AlpacaHTTP/tests/web/*.test.js` (the file form -- the directory form breaks on Node 22), if either `AlpacaHTTP/web/*.js` or `AlpacaHTTP/tests/web/*.js` changed (CI `static-checks`)
7. **zizmor** — only if `.github/workflows/*` changed (CI `zizmor`)

The build and test gates are reported `[SKIP] ... (quick run; PREFLIGHT_FULL=1 runs it, CI always does)`: both `run_all_tests.sh` passes (CI `build-test`, and `build-vendors-shard`, whose three shards each run every third test), clang-tidy and the ASan+UBSan pass (CI `sanitizers`). `PREFLIGHT_FULL=1` runs them too on an arm64 Linux host; they are full rebuilds and the slow part. `build-vendors-shard` in CI builds instrumented for gcov with atomic counters and the full pre-flight does not, so a test that only fails instrumented can pass locally and fail CI; read the failing shard's log, since `build-vendors` only reports that a shard did not pass.

It **auto-installs** a missing tool so its gate actually runs: `shellcheck`/`clang-format`/`cppcheck`/`nodejs` (and, in a full run, `clang-tidy`) via `sudo apt-get`, and `zizmor` as a pinned, checksum-verified release binary cached under `~/.cache` (no sudo). The quick set also runs on macOS with its stock bash 3.2; there the apt installs do not apply, so pass `PREFLIGHT_NO_INSTALL=1` and a missing tool reports `[SKIP]`.

Knobs:
- `PREFLIGHT_BASE=upstream/main ./scripts/ci_preflight.sh` — fork contributors whose PR base is the upstream remote.
- `PREFLIGHT_FULL=1 ./scripts/ci_preflight.sh` — also the build and test gates. Worth it before pushing a runtime C++ change you want proven locally; CI runs them either way.
- `PREFLIGHT_FULL=1 RUN_SANITIZERS=0 ./scripts/ci_preflight.sh` — a full run without the ASan+UBSan pass (on by default inside a full run since #588; CI's `sanitizers` job runs the same configuration on every PR).
- `RUN_TSAN=1` / `RUN_SCAN_BUILD=1` — the TSan stress suite and the Clang Static Analyzer; each builds its own tree and works in either mode.
- `PREFLIGHT_NO_INSTALL=1 ./scripts/ci_preflight.sh` — never apt-install; missing tools are reported `[SKIP]` instead.

It can also exit non-zero before any check runs, when `PREFLIGHT_BASE` (or the default base) cannot be resolved (`ERROR: cannot resolve the diff base '<base>' to a commit.` or `ERROR: no merge-base between the diff base '<base>' and HEAD.`); report that error and the base it tried, not a failing check, and fix the base as the message says.

**Gate:** the script exits non-zero if any check it ran failed or the diff base could not be resolved. If it does, **STOP** — do not push, do not open the PR. Report the failing check(s) to the user and let them fix it, then re-run. A `[SKIP]` appears when a check is not applicable (no matching files changed), when the quick run left a build gate to CI, when `PREFLIGHT_NO_INSTALL=1` left a tool uninstalled, or when `RUN_SANITIZERS=0` opted out of the ASan+UBSan pass in a full run (the quick run skips that pass anyway). Surface a tool or opt-out skip so the user knows CI will still enforce that gate.

## Step 5 — Push the branch

Only after the Step 4 pre-flight is green. If the branch has unpushed commits or no upstream tracking:

```bash
git push -u origin <branch-name>
```

Confirm the push succeeded before proceeding.

## Step 6 — Build the PR

### PR title

- Under 70 characters
- Same verb-first convention as commit messages: Add, Fix, Update, Implement, Validate
- Include vendor/device when relevant
- Examples:
  - `Add ToupTek camera driver with HTTP/UI integration`
  - `Fix iOptron HEM27 Wi-Fi pulse guide timing`
  - `Validate SynScan HEQ5 PRO on arm64 (ConformU <version used>)`

### PR body

Build the body from the branch's commits and diffs. The body is
`.github/PULL_REQUEST_TEMPLATE.md` filled in:

- Every section has real content (Thinking Path, Linked Issues or Issue Description, What Changed, Falsified by, Decision records, Verification, Risks, Model Used).
- Delete the HTML comments.
- Driver PRs: the vendor and device model, the unit-test case and assertion counts, the ConformU result and the report path (`AlpacaCore/conformu/<Vendor>/<Model>/<arch>/`) go under **Verification**.
- Web UI Before / After tables go under **Verification**.
- Do not add a "🤖 Generated with Claude Code" footer; the **Model Used** section is the AI disclosure.
- Check the shape before you submit: save the body to a file and run `python3 scripts/check_pr_template.py --body-file <file>` (pre-flight runs it when `PR_BODY_FILE` is set). The `pr-template` job in `.github/workflows/pr-body.yml` runs the same check on the PR.

### Falsified by (new test cases)

Run `python3 scripts/check_falsified_by.py --base <merge-base>` first; it lists each new or renamed test case in the diff. For every one, draft a line under a `## Falsified by` heading placed after `## What Changed` in the body: `- "<case name>": <production path>:<line> <the one edit that makes the case fail>`. Read the code the case exercises to propose the mutation, then ask the user to confirm or correct each one. Never invent a mutation you have not read in the code. No new cases: keep the section with one line that gives the reason, such as `- None: docs-only change` (`pr-template` refuses a missing section or a bare `None`). Before submitting, save the body to a file and run `PR_BODY_FILE=<file> ./scripts/ci_preflight.sh` (or `python3 scripts/check_falsified_by.py --body-file <file>`); the `falsified-by` job in `.github/workflows/pr-body.yml` runs the same check on the PR.

### Present for approval

Show the user the full PR title and body before submitting. Ask for approval or edits.

## Step 7 — Submit the PR

### Direct contributor

```bash
gh pr create --base main --title "<title>" --body "$(cat <<'EOF'
<PR body here>
EOF
)"
```

### Fork contributor

```bash
gh pr create --repo open-astro/AlpacaBridge --base main --head <username>:<branch> --title "<title>" --body "$(cat <<'EOF'
<PR body here>
EOF
)"
```

After submission, display the PR URL to the user.

## Step 8 — Watch for the review bot (poll every three minutes)

The bot (`.github/workflows/claude-review.yml`) runs automatically on every push to a **same-repo**
PR branch, and to a **fork** PR whose author has write access. On any other **fork** PR it runs only once a maintainer applies the `safe-to-review` label
(`pull_request_target`, gated per-PR — see `.github/instructions/ci-gates.instructions.md` § "Review bot on fork PRs" for why). It is
NOT limited to any one maintainer's own PRs; a fork contributor listed in `allowed_non_write_users`
in that workflow gets reviewed the same way once labeled. Determine which flow applies from the
Step 2 repo detection:

- **Same-repo PR** (origin = `open-astro/AlpacaBridge`): the bot is already running. Follow this
  step and Step 9 as written — poll immediately.
- **Fork PR by an author with write access**
  (`gh api repos/open-astro/AlpacaBridge/collaborators/<author>/permission --jq .permission` is
  `admin` or `write`): the bot is already running, as for a same-repo PR.
- **Other fork PR**: check whether `safe-to-review` is already on the PR:

  ```bash
  gh pr view <number> --json labels --jq '.labels[].name'
  ```

  - **Label present**: the bot is running (or has already posted). Follow this step and Step 9 as
    written.
  - **Label absent**: do NOT poll yet — nothing will happen until a maintainer applies the label.
    Post a comment asking for it instead of asking someone to review by hand:

    ```bash
    gh pr comment <number> --body "This PR is from a fork — could a maintainer apply the \`safe-to-review\` label so the review bot runs?"
    ```

    Then go to Step 10 and tell the user the PR is waiting on that label; once it's applied, resume
    this step with the real poll (not the `BUDGET=0` pre-check: the label re-triggers the bot on
    the same head, see the exit-code notes below).

Every PR gets an automated review (`.github/workflows/claude-review.yml`), posted by the
workflow's own step as `github-actions`. It ends in a verdict line: `✅ Approved` or
`⚠️ Issues found`. After creating the PR (and after **every** push, which restarts a full fresh
review), watch for the next bot comment.

First check whether a verdict for the current head is already there (a fast review, or any delay
between the push and starting the poll). "For the current head" means: the newest `review` check-run on the
head SHA that was not cancelled or skipped has completed (a failed run counts: the assert step can
fail after the verdict was posted), none is still queued or running, and the newest bot verdict
was updated after that run started. Commit dates are not used: a commit's committer date is when it
was made locally, so a verdict on the previous head can be newer than it. The block below applies that
rule every three minutes (`TICK`) within a 95-minute budget (the review job first waits up to 45 minutes for CI's build and test jobs), first look after one tick so a
run just re-triggered on the same head has appeared; `BUDGET=0` gives a single immediate look
when nothing was just re-triggered (do NOT foreground-sleep; run
it with `run_in_background`). It is the same block as `/pr-checker` Step 2:

```bash
PR=<number>; TICK=${TICK:-180}; DEADLINE=$(( $(date +%s) + ${BUDGET:-5700} ))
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
          echo "NO VERDICT for head $SHA: this PR edits the review workflow and the action skipped it. Review it by eye." >&2; exit 2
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
  # that is the two-look cancelled case below, not a skip. see the fork-label rule above.
  if [ -z "$RUN_STARTED" ] && [ "$PENDING" = 0 ] && [ "$SKIPPED" != 0 ] && [ "$CANCELLED" = 0 ]; then
    echo "REVIEW SKIPPED for head $SHA: no run to wait for. Mark a draft ready, or apply or re-apply safe-to-review (see above)." >&2; exit 3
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

**Exit `1` from a `BUDGET=0` pre-check is not a timeout.** Right after `gh pr create` or a push
there is no `review` check-run yet, so the single look finds nothing and exits `1` with "after
0 min": that means **no verdict yet**, start the real poll. Only an exit `1` from the full
95-minute budget is a stall. **Skip the pre-check when the bot was just re-triggered on the same
head** (the maintainer just applied `safe-to-review`, or you just ran `update-branch`): for a
few seconds the only check-run is the old skipped or cancelled one, and the pre-check would
report it as final. Start the real poll instead; its first look comes after one tick.
Exit `2` (the action skipped a workflow-editing PR) and exit `3` (no run will produce a
verdict: the newest run failed, succeeded without publishing one, the job was skipped, or every run was cancelled) both
mean there is no verdict to act on: tell the user, and for exit `3` read the run log first. Exit `4`
(CI red, review skipped: the review job waits for CI's build and test jobs and stops before the
agent runs when one fails or was renamed in `ci.yml`) is a CI failure on this head: fix it and
push; the next push gets the review. Exit `5` (CI did not finish within the wait step's 45
minutes: a fork PR whose CI waits for approval, or a long runner queue) has nothing to fix:
approve or wait for CI, then remove and re-add `safe-to-review` to re-run the review. Neither
is a broken review workflow. If the poll times out, surface
the stall to the user and check the workflow (`gh run list --workflow=claude-review.yml --limit 3`)
instead of restarting the loop blindly. `date -d` is GNU; the skills run on the Linux dev VM.

While waiting, also keep an eye on CI: `gh pr checks <number>`. A red CI check should be fixed
(and pushed) without waiting for the review verdict.

## Step 9 — Act on the review verdict

Read the bot's newest review comment in full. Besides its **Decision records** checklist (one
verdict line per rule in scope; a `defect` line is repeated under Defects), it has two sections (`claude-review.yml` prompt):
**Defects**, which are what made the verdict a rejection, and **Notes**, which never block. Only
Defects are work in this PR. A Note is a follow-up issue only when the user wants one; a Note the
bot marks "out of scope, open an issue" is listed for the user in Step 10, never fixed here.

### Verdict: `⚠️ Issues found`

1. Fix each **Defect** on the branch. Batch ALL fixes into ONE commit/push — every push restarts a
   full fresh review (PR #99 took 46 rounds; don't trickle pushes). A Note is never a reason for
   a push on its own; a mechanical Note (a comment fix, an unused include, a missing test for a
   string this PR added) may ride along in the same commit.
2. A Defect that would need a wrong or unsafe change, or a product decision the user has not
   made, goes back to the user instead of being fixed on faith.
3. Show the user the fixes and the planned push for approval, push once, then return to Step 8
   and poll for the fresh review.

### Verdict: `✅ Approved`

**Do NOT push anything further to this branch — approval is the stopping point.** The Notes an
approval carries are listed in Step 10; open a follow-up issue for one only when the user asks.
Then ask the user for approval to merge; on yes, for a PR into a base with no merge queue
(`gh api "repos/open-astro/AlpacaBridge/rules/branches/<base>" --jq '[.[].type]'` has no `merge_queue`):

```bash
gh pr merge <number> --merge   # a base with no queue only; otherwise see below
```

A PR into `main`, or into a `stable/X.Y` whose ruleset has the `merge_queue` rule, goes through the
merge queue (`ci-gates`, "Merge queue"): add it with the
`enqueuePullRequest` call in `/pr-checker`'s Step 3, not `gh pr merge`, which tries to turn on
auto-merge and fails here because the repository has auto-merge off. The queue runs `ci.yml` on
the merged commit, including `sanitizers-tsan` and `package-deb`, which a PR into `main` skips.
Never pass `--admin` to `gh pr merge`: it bypasses the queue. Wait for the PR to merge or leave the queue with the background block in
`/pr-checker`'s Step 3, and treat a removal like a red CI check: fix, push, poll for the fresh
verdict, queue it again. Never update or rebase the branch because its base moved.

### Follow-up issue format

Match the established pattern (e.g. issues #135–#137 from PR #134). One issue per finding:

```bash
gh issue create --title "<component>: <concise defect summary>" --body "$(cat <<'EOF'
From the PR #<N> review (a Note, non-blocking): <full technical description of the finding,
including file/function references and the suggested fix direction from the review comment>.
EOF
)"
```

Show the user each issue title/body for approval before creating.

## Step 10 — Wrap-up

- Display the PR URL, final verdict, the Notes the final review carried, and any follow-up issues opened
- If no instruction file was updated: "Consider capturing lessons learned in the matching `.github/instructions/` file."
