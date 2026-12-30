---
applyTo: ".github/workflows/**,.github/scripts/**,scripts/**"
---

## CI gates and the review bot

Shared rules for every vendor, moved from `AGENTS.md` (which keeps the core rules
and routes here); the CI section is condensed to author rules. A rule that applies
to a second vendor belongs in the matching shared file, not in a vendor file.

### Review bot on fork PRs (`safe-to-review` label)

The Claude review bot (`.github/workflows/claude-review.yml`) runs automatically on
every push to a same-repo PR branch, and on every push to a fork PR whose author has write
access to the repository (admin, maintain or write; the workflow's `trust` job looks it up). It
skips a draft PR, so pushes to a draft spend no review
runs, and marking the PR ready (`ready_for_review`) starts its first review. Other fork PRs are gated: the bot runs only while a
maintainer has applied the **`safe-to-review`** label — applying it triggers the
first review immediately (once the PR is out of draft), later pushes keep reviewing while the label stays on, and
removing the label stops the bot. Write access or the label is the maintainer's trust decision: the
workflow runs with `pull_request_target` (definition always taken from `main`, so a
fork can't alter the bot's prompt/tools), and the residual risk of the bot *reading*
hostile PR content is accepted by granting write access (someone who could push the branch here
anyway) or, per PR, by whoever applies the label. A failed permission lookup falls back to the label.
The action step sets `allow_fork_prs: "true"`, without which the action skips every fork PR before
the trust job's decision matters.

To let a regular contributor's fork PRs review without the label, give them write access.
A fork contributor without write access who keeps pushing to a labeled PR must be listed in the
workflow's `allowed_non_write_users` input (specific usernames, never `*`): without it, their own
push fails the review job in seconds ("Actor does not have write permissions").

The bot reviews only a head whose CI build and test jobs passed: the job's first step
("Wait for the CI build and test jobs", which owns the list) waits up to 45 minutes for them
and fails before the agent runs when one is red, so a red push costs no review. Only `success`
is green: a waited-for job that is skipped, neutral or ends any other way counts as red, so a
`needs:` or `if:` that skips one cannot let the review run on a red head. The one exception is a
build job that `build-reach` skipped: it counts as green only when `Build not needed (no file reaches the build)`
passed on the same head. The step
matches those jobs' `name:` in `ci.yml`, so renaming one means updating the list in the same
PR (the step fails at once with "never reported" otherwise). The list holds only jobs that run on
every PR into `main` whose files reach the build: a job that skips on such a PR (`sanitizers-tsan`, `package-deb`) would read as red.
`/pr-checker` and `/submit-pr` read that failure as poll exit `4` (CI red: fix and push) or
`5` (CI did not finish in time: approve or wait, then re-run the review), never as a broken
review workflow.

## Continuous Integration and Pre-flight

Related decision: [Documentation drift gates](../../docs/decisions/0003-docs-drift-gates.md).
Each gate script's docstring (for timeouts and the nightly job, the workflow file) is the
authoritative description of what it enforces; the bullets below hold only what an
author must do. Read the docstring before changing a gate.

- CI (`.github/workflows/ci.yml`) runs on every PR and in the merge queue, all on the native arm64 runner. Its jobs, by id (docs-drift check 18 holds this list to the job ids in `ci.yml`, both ways): `build-reach` (on a PR, `scripts/ci_build_reach.py` decides from the changed files whether any can reach the build; when none can (docs, changelog fragments, Markdown, instructions, the `scripts/check_*.py` gates, the unicode scan and merge gate under `.github/scripts/`, workflows other than `ci.yml`, committed ConformU reports; the script owns the list), `build-test`, `build-vendors-shard`, `build-vendors` and `sanitizers` skip, which satisfies their required checks; the merge queue and pushes always build, and the four jobs run when `build-reach` itself fails, issue #2780), `build-not-needed` (passes only when `build-reach` said no, so the review bot can tell a deliberate skip from a red one), `build-test` (vendors OFF, in a `debian:trixie` container, the distribution AlpacaBridge ships for), `build-vendors-shard` (vendors ON, instrumented for gcov, three shards; each runs every third test through `CTEST_SHARD` in `run_all_tests.sh` and uploads its raw coverage JSON), `build-vendors` (the required check and the review bot's wait name it: passes only when all three shards passed, and merges their coverage into per-component and combined line and branch coverage in the job summary (branches without exception branches), enforces full per-file coverage including merge-group commits, and on a PR runs the coverage ratchet), `thread-safety` (Clang lock checks on the ZWO EFW driver only, issue #3552), `fuzz-request-replay` (replays the checked-in corpus of every `AlpacaHTTP/fuzz/` and `AlpacaCore/fuzz/` target with libFuzzer, ASan and UBSan), `sanitizers` (ASan+UBSan), `sanitizers-tsan` (ThreadSanitizer over the `[stress]` connect/disconnect/operate concurrency suite, all vendors ON, run as one Catch2 shard per core in parallel processes, plus `[stress-guard]` for the harness's own self-tests), `format` (clang-format on changed lines), `clang-tidy` (changed lines), `package-deb` (builds the `.deb` in `debian:trixie`, installs it and runs `scripts/check_bundled_gphoto.sh`), `static-checks` (the workflow lists each gate, and docs-drift check 34 compares its script commands with the quick pre-flight), `cppcheck` (changed files), `zizmor` (workflow audit), and `duplication` (PMD CPD duplicated-line ratchet; not a required check yet).
- **Merge queue** (`main`, `stable/6.0` and `stable/7.0`): a PR into one of these branches lands
  through GitHub's merge queue, which runs `ci.yml` on the queued merge commit (`merge_group`) and
  merges only when the required checks pass on it. So a branch never has to be brought up to date
  with its base before it merges: never rebase or update a PR because the base moved, only to
  resolve a real conflict. `main`'s queue is in its own ruleset; the stable queue is the ruleset
  "stable merge queue (6.0, 7.0)", which names each branch, so a new `stable/X.Y` gets a queue only
  when it is added there. Exclude it from "stable branch protection" too, or its PRs must also be up
  to date to merge (`docs/beta-channel.md`; the steps are in `/bump-release`). A `stable/X.Y` that is
  not in the queue ruleset has no queue and must be up to date to merge. `gh api repos/open-astro/AlpacaBridge/rules/branches/<base> --jq '[.[].type]'`
  lists `merge_queue` for a base that has one. `sanitizers-tsan` and `package-deb` skip a PR into
  `main` and run in the queue; they still run on a PR into `stable/**`, and a stable queue runs
  them again (both are required checks there). A failure
  in the queue removes the PR from the queue rather than reddening the PR. Run them on a branch
  before queueing with `gh workflow run ci.yml --ref <branch>`; that
  works only for a branch in this repository, so for a fork PR the queue is their first run.
  `format`, `clang-tidy`, the ConformU step of `static-checks` and cppcheck's check step diff against
  `$GITHUB_BASE_REF`, which a `merge_group` run does not set, so they stay `pull_request` only; a
  job skipped by its `if:` still satisfies a required check. Keep `cancel-in-progress` off for
  `merge_group`, so a run the queue waits on is never cancelled.
- **Hold CI on one PR** (`ci-hold` label, PRs into `main` only): while the label is on, `.github/scripts/ci-hold.sh`
  fails `build-reach`, so `build-test`, `build-vendors-shard`, `build-vendors` and `sanitizers` skip, and it stops
  `codeql.yml`, `conformu-fake.yml`, `suite-install.yml` and `claude-review.yml` in their first job. The skipped jobs satisfy their required
  checks, but the merge queue builds the PR before it merges. Every other `ci.yml` job still runs: `format`, `clang-tidy`
  and cppcheck run on the PR only, so a hold on them would let a PR merge unchecked. Never hold a job that the queue does
  not run and the ruleset requires. The label does not stop a CI run in flight; cancel that by hand (`gh run cancel`).
  When the label comes off, `ci-resume.yml` (`.github/scripts/ci-resume.sh`) re-runs what the hold stopped and any cancelled
  run, then the review. A new held workflow calls `ci-hold.sh` and goes on the list in `ci-resume.sh`.
- **PR body gates** (`.github/workflows/pr-body.yml`; no ruleset requires them, so they hold by convention: never queue a PR while one of them is red, and `merge-gate` reports a red one in the queue, which does not hold the queue yet either (#4351); every job skips on `merge_group`, because the body was judged on the PR): `falsified-by`
  (`scripts/check_falsified_by.py`, pre-flight gate 2b2) needs a `## Falsified by` line for
  every test case the PR adds or renames (see the [testing rules](testing.instructions.md#new-test-cases-name-their-falsifying-mutation));
  `pr-template` (`scripts/check_pr_template.py`, gate 2b3) needs every `## ` section of
  `.github/PULL_REQUEST_TEMPLATE.md` with real content, a `Fixes`/`Closes`/`Resolves`/`Refs #N` link or the template's bold issue labels under Linked Issues
  ("Part of #N" is not a link), a fenced block or inline command under Verification, and a reason
  after a `None` under `## Falsified by` (`- None: docs-only change`; a bare `None` fails).
  A merge-down PR skips `falsified-by`; `scripts/merge_down.py` decides it (`docs/beta-channel.md`).
  `decision-records` (`scripts/check_adr_scope.py`) needs the `## Decision records` section to name
  every record in `docs/decisions/` the PR changes. All three read the body through `env: PR_BODY`
  in CI (never in a `run:` line) and run locally with `PR_BODY_FILE`.
  `gh pr create --body` and agents skip GitHub's template fill-in, so write every section.
- **Merge gate** (`.github/workflows/merge-gate.yml`, `.github/scripts/merge-gate.sh`, the `merge-gate` check, on a merge group only):
  a queued PR merges only when every check on its head ran green, not only the required ones (a skipped job does not count; the newest run of each name decides),
  and the review bot's newest verdict written during the latest `review` run is "✅ Approved". Dependabot PRs, and a PR that edits
  `claude-review.yml` and got no review comment, pass the verdict step with a note. The ruleset does not require `merge-gate` yet, so a failed gate is a report and does not hold the queue (#4351).
- **Decision-record authorization** (`.github/workflows/decision-records.yml`, the `adr-authorization`
  commit status, which no ruleset requires: it holds by convention, as the PR body gates do; `adr-merge-queue.yml` reports that context on the queued merge commit, and never runs on a PR, so a job can't satisfy the check there if the ruleset requires it later): a PR that changes `docs/decisions/` needs a collaborator's `ADR authorized <sha>`
  comment, which holds until a push changes one of the PR's record files; `scripts/check_adr_authorization.py` runs from the default branch, never from the PR. The
  review bot gets the in-scope rules from the default branch's `scripts/check_adr_scope.py --list`, run
  over the base branch's records; when a base with records gives no list, the review does not run. The
  prompt carries one `- NNNN-slug.md rule N: VERDICT: reason` line per listed rule (`--skeleton`), and
  the bot fills each in. The bot runs `check_adr_scope.py --checklist` on its own file and fixes what it
  prints before it ends (its one `python3` Bash rule, #1655), and the same check then fails the job before posting
  when a line is missing, a rule gets two verdicts, or a defect line sits under the approving sign-off.
  Once that check passes, the "Fold the
  decision-record checklist" step puts the checklist in a `<details>` block under a summary of its
  verdict counts, before the post step.
  See `docs/decisions/README.md` ("Changing a record").
- **Layering** (`scripts/check_layering.py`, gate 2f): the vendor-include baselines in the script
  only go down; the PR that deletes includes lowers them. It also enforces CMake rules L1-L3
  (see [CMake and Vendor Integration](packaging-release.instructions.md#cmake-and-vendor-integration)).
- **Contract sweep** (`AlpacaCore/tests/contract_sweep.h`, `test_contract_sweep.cpp`,
  `scripts/check_contract_sweep.py`, gate 2g): every (vendor, device type) pair the server builds
  needs one registry entry; a driver that differs states its expectation in that entry with a
  source (protocol document, hardware run, or assumption), never a copy of the assertions. A
  catalog-built pair cannot be allow-listed. A connectable fake goes in `kFakeConnectableRoster`
  (tier 2); a row whose fake cannot hold a connect open says why in `connecting_unobservable`. Tier 2 also checks each connected DeviceState value's
  JSON type against the ASCOM member table in `test_contract_sweep.cpp`; a new member needs a row.
  Tier 3 faults a fake after a camera, telescope, focuser, rotator or filter wheel operation has started
  and requires that failure after start is never a clean completion; every such tier-2 host needs a
  tier-3 recipe with a `recover`, which a guard case checks.
- **Vendor binaries** (`scripts/check_vendor_binaries.py`, gate 2h, issue #2633): every file git
  tracks as binary under `AlpacaCore/external/` has its sha256 in `AlpacaCore/external/SHA256SUMS`.
  An SDK bump checks the new files against the vendor's download, then runs the script with
  `--write` and commits the manifest in the same commit.
- **Coverage ratchet** (`scripts/coverage_ratchet.py`, the base comparison in `build-vendors`, on a PR only, #2906): compares
  the PR's per-file line coverage (`coverage/combined-raw.json`) with the nearest first-parent ancestor of the base,
  at most 20 commits back, with a `coverage` artifact from a successful push. It names the commit it used. It reports each file whose missed lines (lines gcov saw minus lines that ran)
  grew, and each new file below 100%, with the counts before and after and the line numbers that no longer run,
  matched by gcovr's per-line source hash so a moved line is the same line. Deleting a covered line is not a drop. Older stable branches whose artifacts have only per-file counts compare those exact counts. Main retains the combined report for seven days. When no baseline survives, a head with measured lines and zero misses across every file still proves no drop. A partial head fails without a baseline.
  The step's `COVERAGE_RATCHET_MODE` is `fail`. A drop, a new file below 100%, or a partial head with no coverage
  baseline fails the required all-vendors check. Pushes, PRs and merge-group builds also run `--require-full`
  against their combined raw report. Any uncovered executable line or empty report fails this check.
  The same step runs the branch ratchet (`--branch-mode`, #2958): each file whose missed branches grew, matched by
  line hash and branch index, goes to the summary as a warning. Exception branches do not count: the shards collect
  with gcovr `--exclude-throw-branches`, and the script also drops `throw` branches from older base reports. A new
  file is not reported, because branch coverage has no fixed target. `COVERAGE_BRANCH_RATCHET_MODE` stays `report`
  until branch coverage stops switching between runs of the same source.
  The branch ratchet leaves out the `[stress]` cases, because the branches they take depend on thread timing (#3371): each
  shard runs them last (`BEFORE_STRESS_CMD` in `run_all_tests.sh`) and collects `branches-N.json` before them, and the
  ratchet compares the merged `combined-branches-raw.json` files. A branch that only a `[stress]` case takes is therefore
  not protected. Line coverage still counts every case.
  Check locally first with `scripts/coverage.sh`
  (see [Testing](testing.instructions.md#measure-line-coverage-before-pushing)). Pre-flight runs only
  `--self-test`: a coverage build of the whole suite takes far longer than the quick set's minute.
- **Duplication** (`scripts/check_duplication.py`, the `duplication` job): PMD CPD 7.31.0 over the
  authored C++ trees fails when the duplicated-line share is above `MAX_DUPLICATED_LINE_SHARE`. A line
  covered by several duplications counts once. A PR that removes duplication lowers the constant;
  never raise it. The job runs PMD on the Java that the runner image ships, so it downloads no JDK.
  The pre-flight gate skips with `[SKIP] duplication (no java)` and never installs a JRE.
- **Docs drift** (`scripts/check_docs_drift.py`, a step of the `static-checks` job): its docstring lists all
  checks. The ones authors trip: bump the `zizmor` and the PMD versions and sha256s in `ci.yml` and
  `ci_preflight.sh` together, with the cache key in the `Restore the ...` step before each install (and
  likewise OSV-Scanner's in `osv-scan.yml`; a stale key only misses the cache, since the install
  re-downloads a file that fails the checksum); keep the cppcheck `--suppress` lists identical; give each new CI job id
  a description in parentheses in the roster bullet above; a new `SUPPORTED-DRIVERS.md` vendor
  heading needs its README brand item, the recounted brand word and a
  `SUPPORTED_HEADING_TO_README_BRAND` entry in the same PR; give a new decision record the
  sections and Rules lines `docs/decisions/README.md` describes, and add an Adoption row (in `docs/adoption/`, not the record) when a
  driver starts naming a module's symbol (`TaskClock`, `AsyncOperation`, `StateSnapshot`,
  `kLinkStalenessBound`, `UtcOffset`, a `Locked*` decorator) (checks 22 and 23); keep `SUPPORTED-DRIVERS.md`'s
  `## Updated` date no older than the README badge date; give each workflow cache a key prefix no
  other key starts with; keep `AGENTS.md` under its 15,000-byte budget; keep every error-code
  value written in `AGENTS.md`, the ascom-contract and testing instructions or `driver-build.md`
  equal to `alpaca_errors.h` (check 17); never state a count of the
  blocking-`get_connected()` drivers, name them; keep every `std::regex` in `router.cpp` and the
  per-type `routes/*.cpp` sources `static`; and give every `NOLINT`, `NOLINTNEXTLINE` and `NOLINTBEGIN` its reason on the same line, after the
  check list (`// NOLINT(bugprone-empty-catch): the poll retries`; check 28).
- **Nightly optimized run** (`.github/workflows/nightly-build.yml`, job `test-optimized`, issue
  #1313): `build-vendors-shard` is `-O0 --coverage`, so the all-vendors suite also runs `Release`
  (`-DNDEBUG`) nightly, off the PR path. The nightly `build` job runs only after `test-optimized`
  passes, so a red suite publishes nothing. It also installs the `.deb` it
  builds and runs `scripts/check_bundled_gphoto.sh` before it publishes, as `package-deb` does before
  every merge, so a nightly `.deb` that fails the check is never published. When `main`'s
  `.github/workflows` tree differs from the built commit's by the time the tag moves, the run skips
  publishing with a warning: GitHub refuses that `GITHUB_TOKEN` ref write (403), and the next run builds the new tip.
- **Suite install helper** (`Suite install`, `.github/workflows/suite-install.yml`): runs
  `scripts/tests/suite_install/run.sh`, the shipped helper and units in systemd containers, on a PR that changes the
  helper, its units or those tests. A new input of these tests goes into its `paths:` list.
- **ConformU against the drivers' fakes** (`ConformU fake`, `.github/workflows/conformu-fake.yml`, issues #1637, #2078): the
  test-only `fake_conformu_server`, driven by `scripts/run_fake_conformu.sh`, which runs ConformU for each `run`
  row of `scripts/conformu_fake_runs.tsv` (the rows are whatever `run` records the list holds; the list is the one owner, not this sentence), one matrix job per row (each row restores the pinned ConformU tarball from an Actions cache keyed on its sha256, and a miss downloads it with retries, so a GitHub 5xx no longer fails a row; a `runs` job lists them, and builds libgpiod or the bundled
  libgphoto2 first for a vendor that needs it; a full telescope row takes about 20 minutes on the arm64 runner, a switch row several (ConformU writes every
  switch: 1.5 to 14 minutes on the arm64 runner: iOptron 1m25s, ToupTek 2m45s, OnStep 4m18s, and Gemini 14m22s for the hub's 24 switches), any other row about a minute). On a PR a telescope row runs the PR profile (`FAKE_CONFORMU_PROFILE=pr`, issue #2568):
  ConformU's full-test settings without the extended rate-offset and pulse-guide tests, which pass only with exactly
  those two configuration alerts (`check_pr_profile_run()`); its report names the profile on its first line and
  `check_text()` refuses it in a commit, so a committed telescope report comes from the nightly or a dispatched run. The WandererAstro rotator row runs every full test through `conformance-settings` with `RotatorTimeout` 120 s, because its bounded travel makes one step a 270 degree turn (about 65 s, #3912) and ConformU waits 60 s by default; it passes by the full-run rule, and its report names the timeout on its first line. After the
  conformance run every row also runs ConformU's Alpaca protocol check (`conformu alpacaprotocol`, #3992) against the same server, in both profiles; its report ends in `-protocol.txt` beside the conformance report.
  An error or an issue in it fails the row, an information message does not (`scripts/test_run_fake_conformu.sh` is the script's self-test). The script starts ConformU with at least 64 .NET pool threads: with the default of one per CPU, its camera test runs out of them and counts its own wait, up to 1 s, as the driver's response time (#4304). A covercalibrator row runs it through `alpacaprotocol-settings` with
  `StandardResponseTimeout` 30 s: ConformU waits 10 s by default and real covers take up to 21 s; its report names the timeout on its first line. On a PR the `runs` job keeps only the rows the PR's
  files reach: a shared file the `paths:` list names (the core, the HTTP layer, the server, the run list, the
  workflow) runs every row. A vendor's sources, reports or fakes (`fake_<vendor>_*.h`) select that vendor's rows by
  default. Celestron device-specific fakes select their corresponding rows, and `cgx_motion_bridge.h` and the CGX
  mount fake select the Celestron telescope rows. Only rows marked `run` enter the matrix.
  A file the list does not name (a changelog fragment, docs, a test case) selects nothing, and so does a C/C++ file whose change is only comments or blank lines (`comment_only_change` in `scripts/check_contract_sweep.py`); the nightly run runs them all. The
  server links each vendor that is built and compiles that vendor's hosts under `FAKE_CONFORMU_<VENDOR>`. The run list has one record per `kFakeConnectableRoster` row (`run`,
  or `pending` with a slice and the reason it does not run) and a `no-fake` record per driver with no fake;
  docs-drift check 30 holds it to the roster both ways, so a PR that adds a roster row adds its record. A row runs
  only when its fake can pass ConformU on merit: a fake that does not model the device (a mount that never moves
  or tracks) stays `pending` with its parity gap as the reason, never behind a known-failures list. A new mount row's fake
  answers its own wire commands from the shared `FakeMountMotionModel` (`AlpacaCore/tests/fake_mount_motion_model.h`:
  GOTO travel time, tracking, pulses, MoveAxis, park, home, side of pier; #2614); the iOptron mount row is the first, in
  `FakeIoptronMount`'s ConformU mode; the Bisque, Celestron NexStar, SynScan, ZWO AM, OnStep and Rainbow Astro mount fakes use it too (`FakeBisqueMount`, `FakeCelestronHandset`, `FakeSynScanHandset`, `FakeZwoMount`, `FakeOnStepMount`, `FakeRainbowAstroMount`, whose row is still `pending`), the two Celestron CGX fakes use it in their ConformU mode through `cgx_motion_bridge.h` in the test server (#2692, #2078), and the two Sky-Watcher rows keep `FakeSkyWatcherBoard`'s own motor-step model. It is not a job in `ci.yml`: it runs on a PR only when the PR touches the
  workflow's `paths:` list (the run rows' drivers and fakes, the server, the run rows' device interfaces, the HTTP
  layer, the run script, the run list, the roster header, `scripts/conformu_fake_reach.py`, which selects the rows,
  and `scripts/check_conformu_reports.py`, which decides whether a run passes), nightly on `main` at 04:47 UTC, and on dispatch. Run `python3 -I scripts/conformu_fake_reach.py --check`
  to check the list against run rows, vendor mappings and tracked files (#4176). Review shared server sources
  and script imports when they change. A server that crashes, also when it stops, fails its row (#4305). Its reports are fake evidence, filed under a `Fake*`
  path with a `FAKE REPORT:` first line. `scheduled-failure.yml` watches it by workflow name.
- **Weekly server leak test** (`.github/workflows/server-leak.yml`, issue #3551):
  `scripts/server_leak.py` drives the fake server over HTTP. The job documents the
  growth thresholds and uploads the time series even on failure. Keep the same
  point in each connect and disconnect cycle for every sample so active workers
  do not look like leaked threads. `scheduled-failure.yml` watches it by name.
- **Weekly link check** (`.github/workflows/link-check.yml`, issue #1362): lychee over the Markdown
  files, relative links offline and then `http(s)` links, Mondays and on dispatch only; a host it
  cannot check goes in `.lycheeignore` with a reason line. `scheduled-failure.yml` watches it by
  workflow name, so its failure shows as one tracked issue.
- **Weekly mutation testing** (`.github/workflows/mutation-weekly.yml`, issue #2959): each driver
  has one matrix row or several rows with distinct `shard` values. A shard selects mutations by
  line `ranges` or a compiler source-path `scope`. The rows must cover the driver's intended
  source files and lines without overlap. A row runs `alpacacore_tests` by default and can set
  `test_target` to use a different executable. The final `compare` job fails if any row failed.
  Otherwise it compares the combined shard reports against the driver's baseline by passing
  one `--report` per shard to `scripts/mutation_survivors.py`. A new driver row needs its triaged
  baseline in the same PR. See [Mutation testing with Mull](../../docs/development.md#mutation-testing-with-mull)
  for coverage and timing limits. A manual run accepts a `vendors` input. A step right after checkout
  (`.github/scripts/mull-memory-check.sh`, tested by `scripts/tests/test_mull_memory_check.py`, #3516)
  fails a row whose `workers` times `memory_max` is over the runner's memory less a margin the script sets.
  Before each build, `.github/scripts/test-mull-cleanup.sh` verifies that the cleanup filter runs before Mull and leaves genuine void calls mutable (#3578).
  `max-parallel` caps the rows that run at once; without it a full run starved PR CI and the merge queue (#3716).
  `scheduled-failure.yml` watches the workflow by name.
- **Daily APT install check** (`.github/workflows/apt-install-check.yml`, issue #1360): in a
  `debian:trixie` container it runs the install commands cut out of README.md's Installation
  section (never copied into the workflow), compares the installed version with the newest stable
  Release (a Release under 24 h old may still be missing), fails on any `not found` from `ldd`
  and, from 5.1 on (`--version` is not on `stable/5.0`), runs `alpacabridge --version`.
  `scheduled-failure.yml` watches it by workflow name.
- **Closed threads are locked after 14 days** (`.github/workflows/lock-threads.yml`): every six hours
  `dessant/lock-threads` locks issues and PRs closed with no activity for 14 days; threads closed from
  2026-11-10 on get a comment pointing at a new issue, the older backlog is locked silently.
  `scheduled-failure.yml` watches it by workflow name.
- **Stale issues and stale PRs, both live** (`.github/workflows/stale.yml`, issue #1363): daily, in
  two jobs. `scripts/stale_issues.py` marks an issue after 30 days without activity and closes it 30 days
  later; a mention in a PR or another issue is activity, which `actions/stale` cannot see. `actions/stale`
  handles PRs only (30 and 14 days): a draft PR is marked but never closed (a second step marks PRs with
  closing off). A run by hand is a dry run of both jobs unless its `dry-run` box is cleared. P1, P2,
  `on hold`, `testing` and `safe-to-review` are exempt in both. `scheduled-failure.yml` watches it by
  workflow name.
- **OpenSSF Scorecard** (`.github/workflows/scorecard.yml`, issue #1364): weekly, on pushes to `main`
  and on dispatch from `main`, uploads the Scorecard SARIF to code scanning with
  `publish_results: false` (no public badge). It runs on `ubuntu-latest`, like CodeQL, because the
  action's Docker image is amd64 only. It does not gate merges; `scheduled-failure.yml` watches it
  by workflow name.
- **Authored code badge** (`.github/workflows/authored-lines-badge.yml`, issues #2079, #2739): on every
  push to `main` it writes `scripts/check_docs_drift.py --badge-json` to `authored-lines.json` on the
  `badges` branch, with the shields.io badge drawn from it as `authored-lines.svg`, which the README
  shows. Check 25 holds the README line to that SVG and never to a number, so never paste a count into
  the README.
- **libgpiod and the bundled libgphoto2 are cached** (`deps-gpiod-...` key in `ci.yml`): the jobs that need them (the all-vendors shards, `sanitizers-tsan`, `clang-tidy`) restore one staging tree keyed on the libgpiod pin and `scripts/build_bundled_gphoto.sh`, build both into it only on a miss, and copy it into `/`. Bumping either pin or the script changes the key. `nightly-build.yml` still builds them every run.
- **Every job in every workflow has a `timeout-minutes` bound** (issue #363; docs-drift check 27
  fails a job without one, issue #2059), sized from healthy green runtimes with wide headroom. A `[stress]` regression hangs rather than fails, and GitHub's
  6-hour default wasted six hours of runner time first. Give every new job a bound; when a job
  legitimately outgrows it, raise the number rather than trim the work. `claude-review` (90 min:
  up to 45 waiting for CI, then up to 45 for the review) is outlasted by the 95-minute verdict poll in
  `/pr-checker` and `/submit-pr`; a poll timeout is a re-poll.
- **Pre-flight** (`scripts/ci_preflight.sh`, the `/submit-pr` Step 4 gate) runs the quick set on every
  branch, including docs-only fixes in `/pr-checker`. Its header names the checks left to CI.
  Add new `static-checks` commands to the pre-flight or explain their exception in
  `CI_ONLY_STATIC_GATES` in `scripts/check_docs_drift.py`. The script also runs on macOS's bash 3.2
  (`ci_preflight.sh --self-test`, a step in the `static-checks` job, guards that: issue #1453).
  The build and test gates (both `run_all_tests.sh` passes, clang-tidy, ASan+UBSan) run
  only with `PREFLIGHT_FULL=1` and are reported `[SKIP]` otherwise: CI runs them on every PR, and
  the review waits for them. In a full run the ASan+UBSan pass is on by default (issue #588;
  `RUN_SANITIZERS=0` skips it); `RUN_TSAN=1` adds the stress suite in either mode. **When a
  sanitizer cannot observe a case, rather than having found a defect in it, gate the case out of
  sanitized builds; never loosen the assertion** (example: the `ALPACACORE_TESTS_SANITIZED` guard
  in `AlpacaCore/tests/test_fake_pty_write.cpp`). A genuine finding is a bug: fix it.
- **Pi 4 ASan host limitation:** the Raspberry Pi kernel's 39-bit AArch64 address space cannot host
  ASan; run the sanitizer pass on a 48-bit-VA host, and never read the abort as a pass
  ([failure record](../../docs/failures/0010-rpi4-asan-39-bit-va.md)).
- **cppcheck is pinned to 2.17.x, built from source in CI**: the runner's apt 2.13 classifies some
  checks differently, and pre-flight uses the dev box's 2.17, so the two disagreed.
- **Web UI JavaScript** (the JavaScript steps of the `static-checks` job): `node --check` plus `node --test
  AlpacaHTTP/tests/web/*.test.js` (issue #385). **Pure helpers go in `AlpacaHTTP/web/format.js`,
  not `app.js`**: it touches no DOM, `index.html` loads it first, and its
  `typeof module !== 'undefined'` export block lets the tests `require` it with no browser stub. A
  helper that needs `document` stays in a page script (`app.js`, `add_page.js`). Test one only for
  logic that cannot move to `format.js`: run the named function in a `vm` context with a page stub
  that answers only what it calls, and never assert layout there. The stub of the device list is
  `AlpacaHTTP/tests/web/device_page_harness.js`; any other stub stays in its own test file.
- **Stress suite** (`sanitizers-tsan`, issue #101): TSan over the `[stress]` connect/disconnect/operate
  storms in `AlpacaCore/tests/concurrency_stress.h`. `scripts/check_stress_registration.py`'s docstring
  holds the rules and the masked-pair list. What an author does:
  - **Add a `[stress]` case when you add or substantially change a driver**: one factory and one
    operate callback (`test_touptek_concurrency_stress.cpp` is the shape) in a
    `<something>_concurrency_stress.cpp` file listed inside the vendor's `if(TARGET alpacacore_<vendor>)`
    block in `AlpacaCore/tests/CMakeLists.txt`. Keep example macros in comments; the scan strips
    comments, not string literals.
  - **Wrap every call in `alpacacore::test::StressCallGuard`** (issue #322), never a local
    `try/catch` or `call()` helper: the harness wraps the whole callback in one try, so one throw
    would skip every later call. End the case with all three lines, `INFO(guard.report());`,
    `CHECK(guard.unexpected_count() == 0)` and `CHECK(guard.total_calls() > 0)` (#379, #334).
  - **The guard's constructor argument replaces the default `{NotConnected}` set**: pass
    `{NotConnected, PropertyNotImplemented}`, not `{PropertyNotImplemented}`. A registration that
    runs connected (`fake_mount_server.h`, `fake_skywatcher_mount.h`, a full-seam fake) widens it
    with what a live driver legitimately throws (`InvalidValue`, `MethodNotImplemented`,
    `InvalidWhileParked`); the three not-implemented errors share one code.
  - **SDK callbacks**: the TSan suppressions mute any report with a vendor-blob frame, so a driver
    callback that runs on an SDK thread is visible only through a fake-seam storm; register one in
    the same change that adds the callback.
  - A driver without a registration, or masked by another driver of the same pair, is covered only
    by review against the [concurrency checklist](driver-lifecycle.instructions.md#driver-concurrency--lifecycle-read-before-writing-a-driver).
- **SDK decorators take their mutex on every forward** (#394): `check_docs_drift.py` compares
  `QHYSDK`, `LockedQHYSDK` and the sweep list in `test_qhy_fake_sdk.cpp`, and fails on a forward
  that skips the one-argument `locked([&] {...})` (a `locked(other_mutex_, ...)` fails too), except
  two: `cancel_exposure()`, which takes its own `cancel_mutex_` so it can interrupt a download
  blocked on the handle (#339), and `get_sdk_version()`, which must use `locked(version_mutex_, ...)`
  so the hook never queues behind an in-flight open (#1646). Do not move either back under
  `mutex_`. Model a new decorator the same way.
