# Beta channel and stable branches

Development stays on `main`. Each minor or major release is cut onto a stable branch
`stable/X.Y`, shipped to an opt-in apt `beta` component, hardened with bug fixes only,
and then promoted to stable. Day-to-day PR work on `main` does not change.

## For users: opt in to the beta

**Web UI.** Open the Software Update card on the Server Info tab and set **Update channel** to
**Beta**. One switch changes both halves: the host's apt source and the index the update check
reads, so they cannot disagree. Then press **Check for Updates**. Setting it back to **Stable**
reverses both. See [software-update.md](software-update.md#update-channel) for what the switch
runs and how it is scoped.

**Headless, by hand.** On a host without the card, make both edits by hand and together: the
update check reads only `update_packages_url`, and the install always goes through apt. With the
apt line alone the card never offers a beta. With the URL alone it offers a beta that apt cannot
find. The beta source plus the beta URL below shows in the card as an
override ("set by update_packages_url"): the selector is disabled and you remove the URL line to
hand the channel back to the card.

1. Write the beta apt source, the same file the card's Beta switch writes. Leave
   `openastro.list` at `main`, as the README install step writes it:

   ```sh
   printf '%s\n' 'Types: deb' 'URIs: https://apt.openastro.net' 'Suites: trixie' \
       'Components: beta' 'Architectures: arm64' \
       'Signed-By: /usr/share/keyrings/openastro-archive-keyring.gpg' \
       | sudo tee /etc/apt/sources.list.d/alpacabridge-beta.sources
   sudo apt update
   ```

   An earlier version of this page, and the 5.0.0-beta.5 release notes, said to add `beta` to the
   `openastro.list` line instead. If yours reads `trixie main beta`, change it back to `trixie main`.
   The card does not read `openastro.list`, so with `beta` there it shows Stable while apt still
   installs betas, choosing Stable changes nothing, and choosing Beta makes `apt update` warn that
   each beta target "is configured multiple times".

2. Under `server:` in the AlpacaBridge config set (see [software-update.md](software-update.md)):

   ```yaml
   update_packages_url: https://apt.openastro.net/dists/trixie/beta/binary-arm64/Packages
   ```

The URL names `binary-arm64` on purpose: AlpacaBridge ships for arm64 only.

**Without the apt line**, install one beta by hand: every beta pre-release on GitHub carries
`alpacabridge_X.Y.Z-beta.N_arm64.deb` and its `.sha256` under Assets. Download both, check the
file with `sha256sum -c alpacabridge_X.Y.Z-beta.N_arm64.deb.sha256`, then run
`sudo apt install ./alpacabridge_X.Y.Z-beta.N_arm64.deb`. apt does not offer the next beta to a
build installed this way; repeat the download for each beta, or opt in as above. Once pruning is on (it is off until
`PRUNE_SUPERSEDED_RELEASES` is set), older betas are tags only, with no Release or `.deb`. A pruned
release can be recreated, `.deb` attached, by re-running that tag's original push-triggered `Release`
run (`gh run rerun <run id>`); GitHub allows a re-run only within 30 days of the run.

To check the file was built by this repository's release workflow from the beta's tag, and not
just that it matches its `.sha256`, run on any machine with the GitHub CLI signed in:
`gh attestation verify alpacabridge_X.Y.Z-beta.N_arm64.deb --repo open-astro/AlpacaBridge`.
The same works for a nightly `.deb` and for the `alpacabridge_X.Y.Z_arm64.deb` that every stable
Release carries too. Each attestation, and the SBOM attached to it, is also
listed under the repository's Actions > Attestations.

**Opt out** by choosing **Stable** in the card. On a headless install, delete the beta source
(`sudo rm /etc/apt/sources.list.d/alpacabridge-beta.sources`, then `sudo apt update`) and remove
the beta `update_packages_url` line, so the default URL applies again. If an older opt-in left
`trixie main beta` in `openastro.list`, change it back to `trixie main` too. apt does not downgrade on its own, so a user who leaves mid-beta stays
on the beta build until the stable release overtakes it.

Every stable release is published to both `main` and `beta`, so the beta index always holds the
newest build of either kind.

## Nightly builds

`.github/workflows/nightly-build.yml` builds `main` every night (03:17 UTC, skipped when `main` has not
moved) and replaces the assets of the `nightly-build` pre-release on GitHub, whose tag moves to the built
commit. A nightly is unreleased, unvalidated code for trying a merged fix before a beta carries it;
it is never published to apt. Install it the way a beta is installed by hand above: download the
`.deb` and its `.sha256` from the `nightly-build` release, check the sum, `sudo apt install ./<file>`.

Its version is `<next>~nightly<YYYYMMDDHHMM>.g<sha7>`, where `<next>` is the release `main`'s code
will ship in (`scripts/nightly_version.py`): what `changelog_fragments.py --bump` prints on `main`, but
never below `X.(Y+1).0` once a `stable/X.Y` branch or a `vX.Y.Z[-beta.N]` tag exists, since that line
is built from its stable branch and `main` is already past it. With `stable/5.0` cut, that gives
`5.0.0~beta4 < 5.0.0 < 5.1.0~nightly202610170317.gabc1234 < 5.1.0`: a nightly is never named after, or
sorted below, a stable release that lacks its code, and apt upgrades it to the release `main` ships in.
It also sorts above every beta of the stable line, so apt offers a tester on a nightly no beta of it;
install one by hand. A maintainer can force a build with
`gh workflow run nightly-build.yml --repo open-astro/AlpacaBridge -f force=true`.

The same workflow also builds all vendors `Release` and runs the full test suite (job `test-optimized`),
because CI's all-vendors job is instrumented and unoptimized. The `.deb` is built only after that suite
passes: a failure fails the run and publishes nothing, and the previous nightly stays up.

## Branch model

- `main`: all development. PRs go here as usual.
- `stable/X.Y`: long-lived, cut from `main` when it holds what the release should contain. The
  name is `stable/X.Y`, not `release/...`, because `/bump-release` uses `release/X.Y.Z` for its
  short-lived release PR branch.
- At most two stable branches exist at once: the current stable and, during a beta, the next one.

## Lifecycle of one release

1. **Cut.** Branch `stable/X.Y` from `main`. A release PR on that branch sets `VERSION` to
   `X.Y.0~beta1` (or the next `~betaN`), updates the README badge, and adds
   `docs/releases/X.Y.0-beta.N.md`, generated with
   `python3 scripts/changelog_fragments.py --preview --version X.Y.0~betaN`. Tag the merge
   `vX.Y.0-beta.N`. The `changelog.d/` fragments are not consumed. A legacy
   `## [A.B.C] - UNRELEASED` heading in `CHANGELOG.md` is renamed to `X.Y.0` (heading only), so
   the `.deb` build does not warn that it disagrees with `VERSION`.
2. **Publish.** `release.yml` creates a GitHub pre-release from the notes file, builds the arm64
   `.deb` in a Debian trixie container and attaches it and its `alpacabridge-dbgsym` debug-symbols
   package, each with a `.sha256` (job `deb`, which runs for every tag, stable or beta). The `.deb`
   is also published to the apt `beta` component: job `apt` dispatches the release in the
   apt repository a minute or two after the tag, and a poll there is the fallback. When the repository
   variable `PRUNE_SUPERSEDED_RELEASES` is `true`, job `prune` also deletes the GitHub
   Releases this tag supersedes: beta N removes the releases of `beta.1` to `beta.(N-1)`, and the
   stable `vX.Y.Z` removes every `vX.Y.Z-beta.*` release (`scripts/release_prune.py`). Tags are
   never deleted, and stable releases, `nightly-build` and the betas of another X.Y.Z are not
   touched. Pruning is off until that variable is set.
3. **Fix.** A bug found in beta that the previous stable release did not have is fixed by a PR
   against `stable/X.Y` (see "Rules for the stable branch"); it is not fixed on `main` first and
   cherry-picked. A defect that release also had, or a fix for code the branch does not have,
   goes to `main` as usual.
4. **Re-beta and merge down.** Each batch of fixes becomes the next beta tag. After every beta
   tag, one PR merges `stable/X.Y` into `main` with the merge-commit method (never squash). Its
   head is a short-lived `merge-down/X.Y-to-main` branch cut from `stable/X.Y`, never the stable
   branch itself (the head of a merged PR is deleted, and updating a PR head merges `main` into
   it); a ruleset protecting `stable/**` against deletion and force-pushes is required first.
   **Version files:** every merge down keeps the receiving branch's `VERSION` and README badge, so
   `main` never carries a beta `VERSION` and a dev build from `main` never reports the same version
   as a published beta. The one exception is a merge into `main` that brings a stable release
   newer than `main`'s `VERSION` (step 6, or a hotfix before the next promotion): that release is
   now the newest, so its `VERSION` and badge come across. `docs/releases/` notes and code come
   across as they are. `/submit-pr --merge-down` resolves this in the head before the PR opens.
5. **Promote.** `/bump-release` runs on `stable/X.Y`: `VERSION` becomes `X.Y.0`, the fragments are
   assembled into the dated section, tag `vX.Y.0`. `release.yml` attaches the `.deb` to the stable
   Release as it does for a beta (`alpacabridge_X.Y.0_arm64.deb`). The package goes to both apt
   components.
6. **Final merge down.** Merge `stable/X.Y` into `main` once more. It carries the dated CHANGELOG
   section, the `VERSION` and badge bump (the exception above), and the deletion of the consumed
   fragments. If `main` touched the same lines as a branch fix since the last merge down, the
   maintainer resolves the conflict by hand; merging after every beta keeps these small.
7. **Hotfix.** A stable regression becomes `X.Y.1` on the same branch: fixed on `stable/X.Y`,
   tagged, then merged down. No beta round is needed unless the maintainer wants one. Once
   `stable/X.(Y+1)` exists, merge the hotfix down into both it and `main`, as two PRs with two
   heads (`merge-down/X.Y-to-main` and `merge-down/X.Y-to-X.(Y+1)`; `/submit-pr --merge-down
   stable/X.Y --into stable/X.(Y+1)` for the second), so merging one never deletes the other's
   head. The version-file rule above applies to both; in `CHANGELOG.md` the dated `## [X.Y.1]`
   section is inserted in version order below the receiving branch's sections; the code fix and
   its consumed fragment come across as they are. The falsified-by gate exempts both PRs
   (`scripts/merge_down.py`).
8. **Retire.** `stable/X.Y` stays maintained for hotfixes while the next branch is in beta, and
   retires when the next minor or major is promoted, not when its branch is cut. A retired branch
   stays for history and gets no further tags.

## Rules for the stable branch

- Bug and stability fixes only: crashes, hangs, races, wrong ASCOM behaviour, packaging and
  install failures, and docs fixes for the release itself. No features, no refactors, no new
  drivers. Every fix is also subject to the admission test in the next two bullets.
- A PR targets `stable/X.Y` only when it fixes a defect or regression introduced after the
  previous stable release (the last stable tag before `X.Y.0`; `v4.2.0` for `stable/5.0`), so that
  release did not have the defect. Everything else targets `main`: a defect the previous stable
  release also had (a crash or an issue on the `X.Y.0 promotion` milestone included), and every
  feature, refactor, new driver, test, tooling or docs change. "Fixes a real bug" is not
  sufficient: a long-standing defect is a `main` fix that ships in the next minor. Packaging,
  install and release-docs fixes from the bullet above qualify only when the problem is new since
  the previous stable release; they need no hardware run.
- Some driver changes go to `main` even when the fix meets that test, because each one
  invalidates the hardware validation the beta exists to accumulate and pushes promotion out
  instead of bringing it in: a new SDK seam or a new fake, a change to a capability flag a client
  can read (`CanStopExposure`, `CanPulseGuide`, ...), a rewrite of an exposure or slew state
  machine, and a driver change that would need a fresh ConformU run. New
  test cases over an existing fake are not a new fake: a stable fix carries them as usual,
  including the fake-SDK test `.github/instructions/testing.instructions.md` asks for with a connect-path fix. One case overrides
  this list: a maintainer may admit a fix that meets the test above but hits one of these
  exclusions, by name in an issue on the `X.Y.0 promotion` milestone. That is a deliberate
  decision, not a criterion a contributor can meet by filing an issue, and it never admits a
  defect the previous stable release also had. The question to ask of every stable fix PR is
  whether the defect was introduced after the previous stable release; if not, it targets `main`.
  A PR that misses the bar is retargeted with `gh pr edit --base main` before review, not
  reviewed on the branch.
- Fixes land on the stable branch and reach `main` through the merge down. No cherry-picks.
- GitHub closes `Closes #N` issues only for a PR merged into `main`, so a merged PR into `stable/**`
  closes its issues through `.github/workflows/close-linked-issues.yml` (`scripts/close_linked_issues.py`):
  every issue of this repository named with a closing keyword (`Closes`, `Fixes`, `Resolves` and their
  other forms) in the PR body is closed as completed with a comment naming the PR and merge commit.
  `Refs #N`, other repositories and pull-request numbers are ignored.
- Fix PRs target `stable/X.Y` (`/submit-pr --base stable/X.Y`), run the same CI and review bot, and
  each adds its `changelog.d/` fragment as usual; the fragment travels to `main` in the merge down
  and is consumed at promotion.
- CI and CodeQL also run on pushes to `stable/**`.
- Protection on `stable/**` is two repository rulesets, set in GitHub settings, not in this
  repository. Both allow pull requests only, no deletion or force-push, and only the merge-commit
  method.
  - "stable merge queue (6.0, 7.0)" (id 30092241) covers `stable/6.0` and `stable/7.0`. It has a
    merge queue, as on `main` (`ci-gates`, "Merge queue"): a PR is tested merged with the current
    branch in the queue, so it is never brought up to date by hand. Its required checks are both
    builds, both sanitizers, `package-deb`, clang-format, clang-tidy, cppcheck, zizmor and Static
    checks. It names each branch, so add a newly cut `stable/X.Y` to it, or that branch gets the
    rules below.
  - "stable branch protection" (id 24766374, #924) covers every other `stable/**` branch. It has no
    queue, `Build + test (arm64)` as the one required check, and the branch must be up to date.

  Neither enforces status
  checks on branch creation, so cutting `stable/X.Y` from `main` is not blocked. Classic branch
  protection is not enough for the merge downs: `/submit-pr --merge-down` checks that an active
  ruleset on `refs/heads/stable/**` has the `deletion` and `non_fast_forward` rules and stops
  without it.

## Promotion criteria

All three hold before promoting:

- At least 14 days since the last beta tag with no open regression labelled for that release.
  A major release (`X.0.0`) also needs at least 28 days since its first beta tag, so a major
  release spends at least four weeks in beta even when its last beta came out quickly.
- At least one full rig session by the maintainer on the final beta build.
- A ConformU re-run on the rig for every driver touched during the beta.

Track the hardware work in a GitHub milestone named `X.Y.0 promotion`: one issue for each
ConformU run or hardware check the release waits on. A release is ready to promote when that
milestone has no open issues and the criteria above hold.

## Who does what

The upstream maintainer and diegopereiran cut stable branches, tag betas, promote, and open the
merge-down PR. Contributors send fix PRs against `stable/X.Y` like any other PR.

## Version spellings

Git refs cannot contain `~`, and Debian needs `~` to sort a pre-release below its final version.
The web UI update check compares versions by Debian rules, where `5.0.0-beta.1` would sort above
`5.0.0`; so `VERSION` uses the Debian spelling and only the git tag uses the hyphen form.
`scripts/release_tag.py` maps one to the other for `release.yml`.

| Stage       | Git tag       | `VERSION` file | .deb version | apt component |
| ----------- | ------------- | -------------- | ------------ | ------------- |
| First beta  | v5.0.0-beta.1 | 5.0.0~beta1    | 5.0.0~beta1  | beta          |
| Second beta | v5.0.0-beta.2 | 5.0.0~beta2    | 5.0.0~beta2  | beta          |
| Stable      | v5.0.0        | 5.0.0          | 5.0.0        | main + beta   |
| Hotfix      | v5.0.1        | 5.0.1          | 5.0.1        | main + beta   |
| Next beta   | v5.1.0-beta.1 | 5.1.0~beta1    | 5.1.0~beta1  | beta          |

Debian order: `5.0.0~beta1 < 5.0.0~beta2 < 5.0.0 < 5.0.1 < 5.1.0~beta1`, so a beta user moves to
the stable release when it ships and on to the next beta after, with no manual switching.
`changelog_fragments.py` reads a beta `VERSION` as its base version (`--bump --version
5.0.0~beta2` prints `5.0.0` at least; `--release` takes the bare `5.0.0` only, so a beta never
consumes the fragments).
