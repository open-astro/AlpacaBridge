# Development Guide

AlpacaBridge is developed **Claude-first**: the project ships with [Claude Code](https://claude.com/claude-code) skills that automate the entire driver lifecycle — from scaffolding a new vendor driver through ConformU hardware validation to opening the pull request — and an [AGENTS.md](../AGENTS.md) knowledge base that captures every architecture rule and hardware lesson learned. Start there; the manual build, test, and packaging reference follows for the full picture of how everything works.

For end-user install instructions, see the [README](../README.md).

## Supported platforms

- **Debian 13 (Trixie)** on `arm64` (Raspberry Pi 3B+/4/5, Rockchip SBCs, OrangePi, iOptron iMate) — the only supported architecture
- Linux arm64 only — no amd64/x86_64, no 32-bit, no Windows or macOS

### Development machines

You don't need an SBC to develop — any arm64 machine running a **Debian 13 arm64 VM** makes a fast dev box:

- **Apple Silicon Mac** (M1 or newer) — run Debian 13 arm64 in [UTM](https://mac.getutm.app/), Parallels, or VMware Fusion
- **Windows on ARM laptop** (Snapdragon X, etc.) — run Debian 13 arm64 in Hyper-V or VMware Workstation

Inside the VM the full toolchain, test suite, and CI pre-flight run natively at full speed. USB devices can be passed through to the VM for hardware work, but final ConformU validation should still run on a real supported SBC (see the [`/conformu` skill](#conformu--hardware-validation)).

## Developing with Claude Code

Open Claude Code in the repository root and the skills below are available as slash commands (defined in `.claude/commands/`). Together they cover the whole workflow:

```
/driver-build  →  /deploy-test  →  /conformu  →  /commit  →  /submit-pr
   implement       deploy to SBC     validate      commit       PR + review
```

### `/driver-build` — guided driver implementation

Walks through building, extending, or fixing device drivers:

- Verifies the vendored ASCOM Alpaca API spec is current against ascom-standards.org before any code is written
- Interactive Q&A: device type, vendor, connection method, SDK availability
- Searches INDI/INDIGO for reference drivers with fuzzy vendor name matching
- Creates the feature branch (`driver/<vendor>-<device>`)
- Guides through the 3-layer architecture, SDK cleanup, auto-detection, CMake setup, and AlpacaHTTP/web UI integration
- Enforces Catch2 tests (8 cases, 30+ assertions) and ASCOM Alpaca API compliance
- Validates with ConformU on arm64 and records lessons learned in the instruction files

### `/deploy-test` — push the build to a test SBC

Gets the current working tree running on the test device so ConformU validates the right build:

- Builds the .deb from the working tree (`scripts/build_deb.sh`), reporting exactly what is deployed (branch, commit, dirty-tree state)
- Copies it to the SBC over SSH, installs it, and restarts `alpacabridge.service`
- Verifies the device is reachable and reports the deployed version via the management API before handing off to `/conformu`

### `/deploy-remote-test` — same, for an SBC with no SSH path

For a test SBC reachable only through a Raspberry Pi Connect browser shell (no LAN/SSH):

- Builds the .deb and publishes it as a temporary GitHub pre-release (`test-<suffix>-<hash>` tag) on the project repo
- Prints the paste-ready `curl` / `dpkg -i` / restart / md5 verification commands for the remote shell
- Deletes the pre-release and its tag once testing is done; ConformU then runs on the SBC against `127.0.0.1:6800`

### `/conformu` — hardware validation

Runs ConformU against a connected AlpacaBridge device and processes the results:

- Checks the installed ConformU against the [newest upstream release, pre-releases included](https://github.com/ASCOMInitiative/ConformU/releases) and offers to update before running. On arm64 an installed 4.5.0 or 4.5.1 is always treated as outdated (4.5.0 has the [ConformU 4.5.0 arm64 timing bug](../SUPPORTED-DRIVERS.md); the standard is 4.6.0-rc.1), and the replacement is the sha256-checked 4.6.0-rc.1 GitHub release asset
- Validates the full pass criteria: 0 errors, 0 issues, **and** 0 timing issues (the Timing Summary is a separate pass criterion)
- Saves the logs under `AlpacaCore/conformu/<vendor>/<model>/`
- Updates [SUPPORTED-DRIVERS.md](../SUPPORTED-DRIVERS.md) with the validated entry

### `/commit` — stage, review, and commit

- Assesses the working tree, reviews diffs, flags red flags (SDK bloat, secrets, build artifacts)
- Hard-blocks committing failing ConformU reports
- Updates SUPPORTED-DRIVERS.md and `docs/architecture.md` if driver or ConformU changes are present
- Adds the PR's changelog fragment (`changelog.d/<branch-slug>.md`, never `CHANGELOG.md`); the release derives the SemVer bump from it (new driver = minor, fix/docs = patch, breaking = major)
- Writes verb-first commit messages with vendor/device specificity

### `/submit-pr` — pull request submission

- Safety checks: refuses to PR from `main`, blocks on uncommitted changes and failing ConformU reports
- Auto-detects direct contributor vs fork and handles both flows
- Runs the pre-submission checklist (tests, ConformU, changelog fragment, SUPPORTED-DRIVERS, instruction files, license headers, SDK cleanup)
- Runs the quick pre-flight (`scripts/ci_preflight.sh`) before pushing; CI runs the build and test gates, and the review waits for them
- Builds the PR title and a body that follows `.github/PULL_REQUEST_TEMPLATE.md` (thinking path, linked issues, what changed, falsified by, decision records, verification, risks, model used), then creates the PR via `gh`; the `pr-template` job in `.github/workflows/pr-body.yml` (`scripts/check_pr_template.py`) fails a PR whose body drops a template section or leaves one unfilled, links no issue with `Fixes`/`Closes`/`Resolves`/`Refs #N` (or the bold labels of an in-PR issue description), gives no command under Verification, or writes a bare `None` (no reason) under Falsified by
- Watches for the automated review verdict and batches fixes into single pushes (every push restarts a full fresh review)

### AGENTS.md — the knowledge base

[AGENTS.md](../AGENTS.md) and the shared topic files it routes to ([index](agent-instructions.md)) are the project's living memory: architecture rules, the three-layer driver pattern, ConformU failure patterns, and per-vendor quirks discovered on real hardware. Every driver session ends by updating it — if something surprising was learned, it gets documented so the next session (human or agent) doesn't rediscover it. Read it before touching any driver code.

## Prerequisites

```sh
sudo apt install git build-essential cmake g++ \
    libusb-1.0-0-dev libudev-dev libgpiod-dev \
    libhidapi-dev \
    libltdl-dev libexif-dev libjpeg-dev libraw-dev \
    nlohmann-json3-dev libcurl4-openssl-dev \
    zlib1g-dev libsystemd-dev pkgconf \
    catch2 gcovr
```

This matches the `Build-Depends` field of `debian/control`, the authoritative list, plus `git` and `catch2` for the tests and `gcovr` for `scripts/coverage.sh`, which measures line coverage the way CI does (see [Testing](../.github/instructions/testing.instructions.md#measure-line-coverage-before-pushing)).

libgphoto2 is not taken from apt. A build with `ALPACACORE_ENABLE_GPHOTO=ON` needs the bundled copy first: run `sudo scripts/build_bundled_gphoto.sh` once (it builds the vendored tarball into `/usr/lib/alpacabridge/libgphoto2`; `build_and_run.sh` and `install_alpaca_service.sh` do this for you when the installed copy is missing or at another version), or build into a scratch tree with `scripts/build_bundled_gphoto.sh --destdir DIR` and configure with `-DALPACACORE_GPHOTO_STAGE=DIR`. CMake stops with that instruction when the bundle is missing. On a host with the `.deb` installed, the first `build_and_run.sh` or `install_alpaca_service.sh` run rebuilds the bundle over the package's files, because the package ships no `pkgconfig/` file to read the version from; the rebuild writes that file, so later runs skip it. The gphoto link passes `--disable-new-dtags`, so an executable that links the gphoto driver (the server among them) gets its whole rpath as a `DT_RPATH`, which the loader searches before `LD_LIBRARY_PATH`: in a vendors-ON dev build, `LD_LIBRARY_PATH` cannot override a library found on that rpath.

Verify: `cmake --version` (3.20+), `g++ --version` (GCC 10+, C++20 required).

> `libgpiod-dev` (>= 2.0) is required only for the GPIO-backed power-port Switch drivers (ZWO ASIAIR, iOptron iMate, ToupTek StellaVita). Without it those switches are cleanly disabled at configure time and the rest of the build is unaffected. See [PowerPorts.md](../AlpacaCore/PowerPorts.md).
> `libhidapi-dev` is required for the Astroasis USB HID focuser driver when building with all vendors enabled.

## Build and run

```sh
chmod +x build_and_run.sh
./build_and_run.sh
```

The server starts on port **6800**: `http://localhost:6800/`

### Manual build

```sh
cmake -S AlpacaHTTP -B AlpacaHTTP/build -DALPACACORE_ENABLE_ALL_VENDORS=ON
cmake --build AlpacaHTTP/build --parallel
```

### Build options

| Option | Default | Description |
|--------|---------|-------------|
| `ALPACACORE_BUILD_TESTS` | `ON` | Build unit tests (requires Catch2) |
| `ALPACACORE_ENABLE_ALL_VENDORS` | `ON` | Enable all implemented vendor drivers |
| `ALPACACORE_ENABLE_ZWO` | `OFF` | ZWO cameras, focusers, rotators, switches, filter wheels |
| `ALPACACORE_ENABLE_QHY` | `OFF` | QHY cameras |
| `ALPACACORE_ENABLE_IOPTRON` | `OFF` | iOptron mounts |
| `ALPACACORE_ENABLE_SYNSCAN` | `OFF` | Sky-Watcher mounts through the SynScan hand controller |
| `ALPACACORE_ENABLE_CELESTRON` | `OFF` | Celestron mounts |
| `ALPACACORE_ENABLE_SVBONY` | `OFF` | SVBONY cameras |
| `ALPACACORE_ENABLE_SVBONY_POWER` | `OFF` | SVBONY SV241 Pro power box (Switch; no SDK) |
| `ALPACACORE_ENABLE_SVBONY_FOCUSER` | `OFF` | SVBONY SV242 focuser (no SDK) |
| `ALPACACORE_ENABLE_TOUPTEK` | `OFF` | ToupTek cameras |
| `ALPACACORE_ENABLE_ALTAIR` | `OFF` | Altair Astro cameras (ToupTek OEM; requires `ALPACACORE_ENABLE_TOUPTEK`) |
| `ALPACACORE_ENABLE_PLAYERONE` | `OFF` | Player One cameras |
| `ALPACACORE_ENABLE_GEMINI` | `OFF` | Losmandy Gemini focusers |
| `ALPACACORE_ENABLE_WEEWX` | `OFF` | WeeWX observing conditions |
| `ALPACACORE_ENABLE_OPENMETEO` | `OFF` | Open-Meteo observing conditions (the free forecast API, no key) |
| `ALPACACORE_ENABLE_OPENWEATHER` | `OFF` | OpenWeather observing conditions (the Current Weather API) |
| `ALPACACORE_ENABLE_ALLSKY` | `OFF` | Allsky camera cloud cover: counts the stars in the image an allsky camera publishes (vendored stb_image decodes the JPEG) |
| `ALPACACORE_ENABLE_CONDITIONS` | `OFF` | Conditions safety monitor: safety rules over the bridge's own ObservingConditions devices |
| `ALPACACORE_ENABLE_REMOTEALPACA` | `OFF` | The `remotealpaca` proxied devices over the upstream Alpaca client (decision 0023; needs libcurl): ObservingConditions, SafetyMonitor, Rotator, FilterWheel, Switch, Telescope, Focuser, CoverCalibrator, Dome, Camera |
| `ALPACACORE_ENABLE_ONSTEP` | `OFF` | OnStep mounts |
| `ALPACACORE_ENABLE_SKYWATCHER` | `OFF` | Sky-Watcher mounts direct to the motor controller (EQMOD) |
| `ALPACACORE_ENABLE_BISQUE` | `OFF` | Bisque/Paramount (TheSkyX) telescope support |
| `ALPACACORE_ENABLE_WANDERERASTRO` | `OFF` | WandererAstro CoverCalibrator |
| `ALPACACORE_ENABLE_ASTROASIS` | `OFF` | Astroasis Oasis Focuser |
| `ALPACACORE_ENABLE_DEEPSKYDAD` | `OFF` | Deep Sky Dad FP1/FP2 flat panel (CoverCalibrator) |
| `ALPACACORE_ENABLE_PEGASUSASTRO` | `OFF` | Pegasus Astro Falcon Rotator v2 |
| `ALPACACORE_ENABLE_PRIMALUCELAB` | `OFF` | PrimaLuceLab ESATTO / SESTO SENSO 3 focuser, ARCO rotator, ALTO cover motor and GIOTTO flat panel |
| `ALPACACORE_ENABLE_RAINBOWASTRO` | `OFF` | Rainbow Astro RST/MC mounts |
| `ALPACACORE_ENABLE_JACKERY` | `OFF` | Jackery Explorer power stations over Bluetooth LE (SafetyMonitor, read-only Switch); links libsystemd (decision 0028) |
| `ALPACACORE_ENABLE_GPHOTO` | `OFF` | libgphoto2 DSLR/mirrorless cameras (Canon, Nikon, Sony) |

## Running tests

```sh
./run_all_tests.sh
```

The build runs at `nproc`, but `ctest` runs at twice that: most of the suite
waits on fake hardware in real time rather than computing, so tying it to the
core count leaves the machine idle. Override with `CTEST_PARALLEL` on a machine
where that is too aggressive:

```sh
CTEST_PARALLEL=4 ./run_all_tests.sh
```

With `CTEST_RERUN_FAILED=1` a failed run reruns only the failed cases, alone and serially, and
that rerun is the verdict. The nightly jobs set it: the all-vendors suite under sanitizers lost a
scheduler race in a different case most nights, while a real finding fails again alone. PR CI
does not set it, so an assertion that depends on the scheduler still surfaces there.

`run_all_tests.sh` also guards against a shrunken suite. `ctest --no-tests=error` fails only a
run that finds zero tests, so a vendor target that silently stops configuring would still pass
with most of its cases gone. After the build the script counts the tests with `ctest -N`
(AlpacaCore in its subdirectory, AlpacaHTTP as the rest of the tree) and fails, naming the
configuration, the count found and the floor, when AlpacaCore or AlpacaHTTP finds fewer than its
floor. The floors sit at the top of `run_all_tests.sh`, keyed by `ALPACACORE_ENABLE_ALL_VENDORS`
(`OFF` or `ON`), about 10% below the counts at the time they were set; any other value has no
floor and fails. When tests are removed on purpose, lower the floor in the same PR; when the
suite grows a lot, raise it so the guard stays tight.

`run_all_tests.sh` builds both suites in one tree, `AlpacaHTTP/build` (issue #1251): AlpacaHTTP
adds AlpacaCore as a subdirectory, so the core tests land in `AlpacaHTTP/build/AlpacaCore/tests`
and every AlpacaCore source is compiled once. Or manually, from the repository root:

```sh
ctest --test-dir AlpacaHTTP/build              # both suites
ctest --test-dir AlpacaHTTP/build/AlpacaCore   # AlpacaCore only
```

Filter by tag: `AlpacaHTTP/build/AlpacaCore/tests/alpacacore_tests [zwo][camera]`
Exclude hardware tests: `AlpacaHTTP/build/AlpacaCore/tests/alpacacore_tests ~[hardware]`

These assume the tree `run_all_tests.sh` just made. A full pre-flight (`PREFLIGHT_FULL=1`)
leaves a different one there (see below), so after one, rebuild rather than filtering against
what is left.

Before pushing, run the quick pre-flight:

```sh
./scripts/ci_preflight.sh
```

The default run builds nothing. Both `/submit-pr` and `/pr-checker` use it, including on docs-only branches. It runs the Python gates and the unit tests under `scripts/tests`. Set `PR_BODY_FILE` to check a draft PR. The [script header](../scripts/ci_preflight.sh) lists the exceptions left to CI. Docs-drift check 34 compares the commands in the `static-checks` job with the script and flags any gap outside `CI_ONLY_STATIC_GATES`.

It also runs on macOS with the stock bash 3.2 (pass `PREFLIGHT_NO_INSTALL=1` there). `./scripts/ci_preflight.sh --self-test` checks the script itself (bash 3.2 guards, empty-diff SKIPs, quick-run SKIPs, no bash 4 construct); the CI `static-checks` job runs it on every PR.

The build and test gates are reported `[SKIP]` in that run, because CI runs them on every PR and the review bot waits for them before it reviews. `PREFLIGHT_FULL=1 ./scripts/ci_preflight.sh` runs them locally on an arm64 Linux host too: both build+test configurations (vendors OFF and ON), clang-tidy, and the ASan+UBSan pass, which is on by default inside a full run since #588 and runs last, after zizmor; `RUN_SANITIZERS=0` opts out. The opt-in `RUN_TSAN=1` and `RUN_SCAN_BUILD=1` passes build their own trees and run in either mode.

### Replay a nightly mount sequence

The nightly `mount-sequences` job runs 128 fresh seeds for each mount with a sequence test
(ZWO AM, OnStep, iOptron, Bisque, SynScan, Celestron NexStar and Sky-Watcher), even on an
unchanged commit. PR tests keep three or four fixed seeds per mount. If a nightly fails, download that mount's `<vendor>-mount-sequence` artifact.
Check out the revision in `failure.json` and build with that vendor and tests enabled.
Run the following command on arm64 from the repository root.

```sh
python3 scripts/nightly_mount_sequences.py AlpacaCore/build-nightly/tests/alpacacore_tests --replay failure.json
```

Replay keeps each recorded link fault with its command. Removing a command also
removes its fault. The runner first removes groups of commands, then single commands. It keeps the last
action and accepts a deletion only if the same check fails with the requested steps.
This gives a sequence where no single earlier command can be removed. It does not
search every possible subsequence. A timeout or crash can leave only the seed.
To run the original sequence, set `MOUNT_SEQUENCE_SEED` to the recorded seed and run
`alpacacore_tests "[<vendor>-sequence]"`.

To add a mount, describe its fake to `WireSequence` with a `WireMount`
(`AlpacaCore/tests/mount_sequence.h`), as `test_onstep_mount_sequences.cpp` does, and add a row to
the nightly job. A fake with its own motion or its own link, such as the Sky-Watcher board over UDP,
derives from `SteppedSequence` (`test_skywatcher_mount_sequences.cpp`). The test trusts the state the
fake reports: a fake that keeps any motion outside its `FakeMountMotionModel` must set `WireMount::state`,
or a moving mount reads as at rest and the checks pass. A known driver defect gets a
flag in `MountTraits` that names its issue (`WireMount::traits`, or `traits_` in a `SteppedSequence`). Remove the flag
with the fix.

### Mutation testing with Mull

Line coverage says a line ran; a mutation run says whether a test fails when the line is wrong.
[Mull](https://github.com/mull-project/mull) mutates one driver's sources, runs the whole test binary
against each mutant and reports the mutants that no test killed (the survivors). Issue #2959 tried it on
WeeWX and Astroasis and made it a weekly job; gphoto, SVBONY, ToupTek and Player One followed. It is not a pull request check.
Several drivers run in shards because one job cannot hold them (#3166, #3259, #3546).

#### The weekly job

`.github/workflows/mutation-weekly.yml` ("Mutation testing (weekly)") runs every Saturday at 03:17 UTC,
and on demand from the Actions tab (`workflow_dispatch`). At most 20 rows run at once (`max-parallel`), which leaves
arm64 runners for pull requests and the merge queue (#3716), so a full run takes about a day. It has one or more matrix rows per driver on an arm64 runner. Each row installs clang 18 and
Mull 0.39.1 (`mull-18`) from the Mull project's Cloudsmith
repository, builds the row's test executable with only that driver enabled and the Mull plugin in the
compiler, runs `mull-runner-18` over the whole binary and uploads the report as the `mull-report-<vendor>` artifact (kept
7 days; a shard's is `mull-report-<vendor>-<shard>`). A final `compare` job fails when any row did not
succeed, and otherwise downloads the reports and runs `scripts/mutation_survivors.py` once per driver,
with one `--report` per shard of that driver.

Before Mull runs, `.github/scripts/mull-cleanup.cpp` marks destructor calls on temporary
stack objects as compiler-generated (line zero). At `-O0 -g`, the filter checks for a direct call
on stack storage without a variable declaration in the debug information. For an array element,
the filter checks every possible base object. This keeps Mull from reporting
the removal of a temporary's destructor as the removal of the source call. The weekly build runs
`.github/scripts/test-mull-cleanup.sh` with the same plugins in the same order. It checks that a real
void method and an explicit destructor call still produce mutants.

#### Sharding a driver

A hosted job may run 360 minutes, and a driver of about 900 mutants on four cores takes longer. Use
several matrix rows with the same `vendor` and distinct `shard` values. A row can use `ranges` to
select files or line spans (`<file>:<first>-<last>`) through Mull's `mutationRanges` file, `scope`
to select source files with a compiler regex, or both: `scope` narrows the build to some files and
`ranges` splits one of them across rows. Each row builds the whole driver and runs
`alpacacore_tests` unless it specifies another `test_target`. All WandererAstro shards set
`libstdcxx_assertions: true` so the entire test build checks libstdc++ preconditions, including
invalid optional access introduced by a mutant.

The weekly comparison merges every shard and checks the combined report against the driver's baseline.
When comparing a single shard locally, pass `--scope` to reject mutations outside the chosen regex and
show baseline entries that disappeared within its scope. When changing shard boundaries, verify that
the union of their mutation IDs matches an unsharded build and that no ID appears twice.

- The rows must cover the intended source files and lines without overlap. End a file's last line
  range past its current last line (`2001-999999`) so added lines stay covered.
- A shard that reports no mutants fails the comparison.
- Each run of the test binary starts through `.github/scripts/mull-test-scope.sh` (Mull's `--test-program`) in its own
  systemd scope (3 GB, or the row's `memory_max`), so a mutant that allocates without end (gphoto's zero-length bulb
  poll passes 20 GB) is killed alone, counts as killed, and cannot take Mull or the 16 GB runner down (#3259). Mull
  itself runs with no limit. A row with more than the runner's 4 workers (`workers`) lowers `memory_max` so that
  workers times the cap stays under 16 GB: SynScan's 16 workers at 3 GB each starved the runner, which lost contact
  after 4.6 h; at 768M each its runaway mutants were killed alone at about 784 MB (#3274).
  The job now fails in seconds, right after checkout and before the build, when a row's workers times `memory_max` is over the runner's
  memory less a margin set in the script, naming the row and both values (`.github/scripts/mull-memory-check.sh`, #3516).
- The same wrapper passes `--abort` to Catch2, so a mutant's run ends at the first failed check. One failure kills the
  mutant, and a `[!shouldfail]` case that fails as expected does not count, so the verdicts stay the same. A survivor
  and a mutant that hangs still take their full time.
- `mutant_timeout_ms` must stay well above the clean run of the whole test binary, or the row fails at the warm-up
  with `Original test failed (warmup run)` and `status: Timedout`. The `FAILED` lines above it are the `[!shouldfail]`
  self-tests. It does not bound a mutant. The shared tests and mount scenarios make every driver's clean run longer:
  in run 51933180844 WeeWX, Astroasis and GPhoto passed their 30 s, so set about twice the measured time.
- Split by where the slow mutants are, not by mutant count: a mutant that hangs holds a worker for Mull's
  timeout (ten times the warm-up run, by the trial's reading). Bisque's protocol wrapper had 13% timeouts, so two
  rows share it, with only the small files next to it. Measure a shard's wall time on the first weekly run and move a boundary if
  it nears 360 minutes.
- The weekly job passes `--no-mutant-output`. Mull otherwise keeps the output of each mutant in its own memory, outside
  the cap. With `--attempt` in place of `++attempt` in the CGX driver's `stop_axes_checked()`, the tests log over 1 GB
  in two minutes (#3716). Run a survivor by hand to read its output.
- Celestron (#3672) uses 24 rows of 16 workers and eight of 8 workers, at 768M per test, with libstdc++ assertions.
  The clean run grew from 9.7 to 14.4 minutes in the week before run 51933180844, and six rows passed the
  360-minute limit with 2 to 7 mutants left. Each became two rows.
  In run 52025148641 the clean run took 16.8 minutes. Part-18 passed the limit with 2 mutants left, and part-19b and
  part-20 took 317 and 336 minutes. Each of the three became two rows. A mutant that hangs now holds a worker for
  168 minutes.
  The eight were first three rows of 16 workers that lost their runner in run 49766611875, after 121 to 264 minutes. One of
  them lost it again with 8 workers (run 49915493015), so the worker count was not the cause.
  The full arm64 binary took 559 seconds after #3638 and the new tests. Across 4,648 distinct
  mutation IDs, the measured work would take about 3,300 minutes on 16 workers, which would fill
  about ten 360-minute rows before allowing for slower runners, so the work was split across twenty. Each of those twenty estimates the sum of its
  worker times divided by 16, adds 34% for runner differences, then allows the longest run
  to start last. A timeout costs ten clean runs (93 minutes). The largest row needs about
  300 minutes for mutations. Allow another 19 for warm-up and baseline and 10 for setup and build.
  Check the first hosted run against the 360-minute limit before changing the split.
  Keep two entries if the comparison suggests pruning them. The CGX resolver gap depends on
  address order. When the IPv4 fake answers first, the connection succeeds before the cancellation
  check. The NexStar socket reset (`celestron_protocol_wrapper.cpp:1114`) survived a separate full
  replay. Both negative descriptor values mean the socket is closed.
- OnStep (#3546) uses five rows for the telescope and five for the protocol, accessories and catalog.
  Each uses 16 workers, 768M per test and a 330-minute job limit. The build enables libstdc++ assertions.
  These catch invalid indices in the two axis flags and the status string, where an unchecked read could
  previously succeed by chance. The clean test binary took about 7.5 minutes on arm64 after #3544.
  The split uses elapsed time for each mutation. A row with a timeout reserves ten clean runs of wall time
  even if that mutation starts last. The descriptor assignment and poll cancellation mutations hit this
  deadline on arm64. Check the first hosted run before relying on the board estimates.
  When two runs disagree, replay the instrumented test binary with the full Elements mutant ID set to
  `1` in its environment. Before #3578, Mull sometimes removed a temporary destructor and kept
  the call named in the report (#3418). Check the generated code when a hand edit gives a different
  result. The filter leaves named locals and indirect calls alone.
  For example, a tracking update and a switch link check survived in some runs and failed in others.
  Recheck the failing assertion or crash before pruning an entry with conflicting results.
- Sky-Watcher (#3673) uses ten rows with 16 workers each and 768M per test. The clean binary took 9 to 10 minutes
  on arm64. The build enables libstdc++ assertions to catch a serial scan that reads an empty
  USB descriptor. A watchdog bounds the silent UDP handshake if a mutation removes the socket timeout.
  To adjust the ranges, measure the full test binary for each mutant. Divide each row's total by 16,
  allow for its longest run starting last and include both clean runs. The pulse slot index mutation
  at line 7565 in `stop_pulse_op` hung during the contract sweep. Count it as ten clean runs
  (97 minutes) in part 8. With 34% extra time for runner differences, the longest estimate is
  307 minutes before setup. Check the first weekly run against its 360-minute limit.
  Replay the cancellation mutation in `hold_for_sky_locked` before pruning its baseline entry.
  The #3669 replacement case caught it intermittently and the full replay passed.
- Issue #3274 records the speedups. The original Celestron and Sky-Watcher trials took 935 and
  1205 seconds per test binary respectively (#3166, #3255). A job that reaches the hosted time limit
  writes no report.
- ZWO (#3674) runs the camera, EAF, EFW and CAA SDK wrappers in `alpacacore_zwo_c_api_tests`.
  Only this binary replaces the SDK entry points with fakes. The main `alpacacore_tests` binary
  owns every other file, including the shared camera, switch and camera identity sources. To check
  the split when either suite changes, run both on the shared sources and compare the full mutant
  IDs. A kill in the other binary disappears if the owning suite does not catch the same edit.
  Each mutation belongs to one row because the comparison concatenates the reports.
  The twelve main rows use the measured time per mutant on arm64. Each estimate adds a third
  to the total worker time divided by 16, then adds the longest single run. A row with a timeout
  allows 79 minutes for that last run (ten times the slowest clean run of 475 seconds).
  In [run 49619729990](https://github.com/open-astro/AlpacaBridge/actions/runs/49619729990)
  the longest main row (mount-2) took 183 minutes of its 360-minute limit. The separate SDK row
  took under three minutes of its 90-minute limit.
- GPhoto and Player One (#3577) are split the same way. `alpacacore_gphoto_c_api_tests` owns the libgphoto2
  wrapper, and `alpacacore_playerone_c_api_tests` owns the two Player One SDK wrappers and the camera listing,
  which reaches the SDK through them. Every other file of the two drivers stays with `alpacacore_tests`. Both
  suites ran on the moved files: the main suite killed 1 of the 197 GPhoto edits and 3 of the 191 Player One
  edits, and the C API suites kill the same four. The hosted runs then confirmed the kills, and the `misreport`
  entries that blamed the missing binary were pruned. Wall times on the arm64 runner: `gphoto` `main` 65 minutes and
  `sdk` 2, `playerone` `main` 287 minutes and `sdk` 1.
- A manual run takes a `vendors` input (space-separated vendor names, empty for every row). A row of another
  vendor finishes at once, doing nothing. `compare` only visits drivers that have a file in
  `scripts/mutation_baselines/`.
- The Gemini power hub protocol and flat panel driver shards enable libstdc++ assertions to detect
  invalid array indices and reads of empty optionals.
- Bisque has seven rows and RemoteAlpaca six: the 2-shard trial (issue #3166) measured 598 and 1020 minutes
  on a loaded x86_64 host, which divide by four and five to fit even at 1.5 times slower on the arm64 runner.
  Bisque's rows 1 and 3 were then split into 1a, 1b, 3a and 3b: in run 49766611875 row 1 took 335 of its
  360 minutes and row 3 was cancelled at the limit (#3716). Row 4 was split into 4a and 4b after run 50470332417
  stopped it at the limit with 2 of 249 mutants left. The same run brought two rows near the limit, so WandererAstro's
  wheel-1 (355 minutes) became wheel-1a and wheel-1b, and QHY's focuser-wire-1b (340) became 1b and 1c.
  RemoteAlpaca's shard 3 was then split into 3a and 3b, and ten Gemini, QHY, WandererAstro, ToupTek and
  RemoteAlpaca rows into 23, after run 47633472569 stopped them at 360 minutes (#3259). Those cuts are by mutant
  count from the 12-01 full reports; re-measure them on the next weekly run.

Each driver that has a baseline keeps it in `scripts/mutation_baselines/<vendor>.json`. It lists every survivor a person
has triaged and accepted, each with a `classification` and a one-line `reason`:

- `equivalent`: the mutant behaves like the original, so no test can tell them apart.
- `misreport`: Mull says it survived, but the same edit applied by hand fails an existing case.
- `skipped-gap`: a real gap that was left on purpose, with the reason (a seam that does not exist yet,
  a build mode CI does not use).

An empty baseline (`[]`, as Altair's is) is valid: every survivor is a new one, so the comparison fails on any
survivor at all.

The script keys a survivor by its file, its Mull mutator and the text of its source line, not by line
number. New entries can record the occurrence, edit range, and replacement to distinguish mutants
that share a key. Inserting an identical line earlier in the file changes the occurrence in these
entries, so check the mutation again before updating its baseline. The script prints the score, fails
on each **new** survivor, and lists the baseline entries that no longer survive.

#### When the job fails

A failed run opens one issue, `Scheduled run failing: Mutation testing (weekly)`, or comments on it
(see [Scheduled run failures](#scheduled-run-failures)); the next green run closes it. Open the run's
job summary: it lists each new survivor as its file and line, its Mull mutator and the source line. The
artifact's `<vendor>.json` is the full report, in the
[Mutation Testing Elements](https://github.com/stryker-mutator/mutation-testing-elements) format.
For each new survivor:

1. Apply the same edit by hand and run the suite. If a case fails, it is a `misreport`.
2. If no input can make the mutant behave differently, it is `equivalent`.
3. Otherwise it is a real gap: write a test that fails with the edit and passes without it, with its
   `## Falsified by` line naming the mutant.

Add a misreport or an equivalent mutant to the baseline with its reason. A failed build or a failed Mull
run is not a survivor: read the step log.

#### Pruning a baseline

Some older entries describe temporary destructors. A single mutation ID can also remove a real
call. Keep ambiguous entries until a complete weekly run confirms which IDs no longer survive.
If an entry still survives and its reason cites a temporary destructor, inspect the remaining variants
and triage it again before accepting that explanation.

The summary lists a baseline entry that no longer survives (a new test kills it, or its line changed or
went away) under "baseline entries no longer survive". It does not fail the run. Delete those entries in
the next pull request that touches the driver or the baseline, so a stale entry cannot accept a later
survivor on the same line.

#### Adding a driver

1. Run Mull locally on the driver (below) and check every survivor by hand.
2. Write tests for the real gaps.
3. Generate the baseline from a run on the branch with the tests:
   `python3 scripts/mutation_survivors.py --report mull-report/<vendor>.json --new-baseline > scripts/mutation_baselines/<vendor>.json`.
   It writes every survivor with an empty `classification` and `reason`. Fill in both for each entry;
   the script refuses an entry without them.
4. Add a matrix row (or, past one job's 360 minutes, several rows; see "Sharding a driver") to
   `mutation-weekly.yml`: `vendor` (the directory under `AlpacaCore/src/vendors/`
   and the baseline name), `option` (the `ALPACACORE_ENABLE_` suffix), `packages` (its extra `-dev`
   libraries from the Ubuntu archive), `mutant_timeout_ms` (Mull's `--timeout`, which bounds only the warm-up
   and the clean baseline run: above the binary's own run time; each mutant gets ten times the baseline run),
   `minutes` (the job bound) and, when the binary waits more than it computes, `workers` and `memory_max`.
5. Check that the compare passes:
   `python3 scripts/mutation_survivors.py --report mull-report/<vendor>.json --baseline scripts/mutation_baselines/<vendor>.json`
   (repeat `--report` for each shard's report).

#### Running it locally

Debian 13, clang 18:

```sh
# Mull 0.39.1 for LLVM 18 from the project's Cloudsmith apt repository
curl -1sLf https://dl.cloudsmith.io/public/mull-project/mull-stable/gpg.key \
    | gpg --dearmor -o /usr/share/keyrings/mull-stable.gpg
echo 'deb [signed-by=/usr/share/keyrings/mull-stable.gpg] https://dl.cloudsmith.io/public/mull-project/mull-stable/deb/debian trixie main' \
    > /etc/apt/sources.list.d/mull.list
apt update && apt install mull-18 clang-18 llvm-18-dev

mkdir -p AlpacaCore/build-mull
cleanup="$PWD/AlpacaCore/build-mull/mull-cleanup.so"
clang++-18 -std=c++17 -fPIC -shared -fno-rtti -I/usr/lib/llvm-18/include \
    .github/scripts/mull-cleanup.cpp -o "$cleanup"
.github/scripts/test-mull-cleanup.sh "-fpass-plugin=$cleanup" -fpass-plugin=/usr/lib/mull-ir-frontend-18

cat > mull.yml <<'EOF'
mutators: [cxx_all]
includePaths: ["vendors/weewx/"]  # mutate only this vendor
timeout: 30000                    # ms per mutant
EOF

export MULL_CONFIG=$PWD/mull.yml
CC=clang-18 CXX=clang++-18 cmake -S AlpacaCore -B AlpacaCore/build-mull -G Ninja \
    -DCMAKE_BUILD_TYPE=Debug -DALPACACORE_ENABLE_ALL_VENDORS=OFF -DALPACACORE_ENABLE_WEEWX=ON \
    -DALPACACORE_BUILD_TESTS=ON \
    -DCMAKE_CXX_FLAGS="-O0 -g -grecord-command-line -fpass-plugin=$cleanup -fpass-plugin=/usr/lib/mull-ir-frontend-18 \
-Wno-error=unused-const-variable -Wno-error=unused-function -Wno-error=unused-private-field"
ninja -C AlpacaCore/build-mull alpacacore_tests
(cd AlpacaCore/build-mull/tests && mull-runner-18 --workers 10 --allow-surviving \
    --reporters IDE --reporters Elements --report-dir mull-report --report-name weewx ./alpacacore_tests)
python3 scripts/mutation_survivors.py --report AlpacaCore/build-mull/tests/mull-report/weewx.json \
    --baseline scripts/mutation_baselines/weewx.json
```

- `MULL_CONFIG` must be set when you build: the compiler plugin reads it.
- The `-Wno-error` flags are needed only because clang 18 with the other vendors off flags unused
  constants under `-Werror`.
- Without `--allow-surviving`, `mull-runner-18` exits nonzero when any mutant survives.
- `mull-runner-18 --dry-run` printed nothing useful in the trial; run the real thing.
- Run the whole test binary, not one tag: catalog and stress cases outside `[weewx]` kill WeeWX
  mutants too. With `[weewx]` alone the trial scored lower (205 killed of 268).
- Cost on a 12-core x86_64 VM: build about 2 minutes; run about 14 minutes for WeeWX's 268 mutants
  and about 9 minutes for Astroasis's 212 (one baseline run of the binary is about 25 s). SVBONY's
  binary runs about a minute, so pass `--timeout` above that (the trial used 187800 ms); its 680 mutants
  took 47 minutes on 20 workers and 166 minutes on 6.
- SVBONY's SDK is an arm64 static library. On x86_64 the trial linked a stub archive with one empty
  function per `SVB*` name in `SVBCameraSDK.h` and turned the architecture check in its
  `CMakeLists.txt` into a message; the tests use the fake SDK, so the stub is never called. Keep both
  out of the tree. The wrapper's own cases are in a second binary,
  `alpacacore_svbony_c_api_tests`, which the weekly job does not run, so the baseline lists the wrapper mutants
  they kill as `misreport`.
- Altair also enables ToupTek because it uses the ToupTek camera driver. The weekly row instruments
  only `AlpacaCore/src/vendors/altair/`. The catalog test checks factory availability without
  constructing or connecting a camera.
- ToupTek's SDK is an arm64 shared library (`libtoupcam.so`). On x86_64 the trial linked a stub library with
  one empty function per `Toupcam_*` name and turned the architecture check in its `CMakeLists.txt` into a
  message; the tests use the fake SDK, so the stub is never called. Keep both out of the tree. The
  StellaVita Switch needs `libgpiod` 2 (the weekly job installs it for every row). The binary runs about
  70 s, so pass `--timeout` above that (the trial used 205200 ms); its 1137 mutants took 285 minutes on 6
  shared workers. The weekly job runs `alpacacore_tests`, which exercises the shared wrapper with
  `FakeApi`. It skips `alpacacore_touptek_c_api_tests`. The baseline lists mutations caught only by
  that separate binary as `misreport`.
- Player One has 893 mutants and its binary runs about 52 s, so the trial used `--timeout 156600`
  (156.6 s, 3 times the 52.2 s warm-up); the second run took 200 minutes on 6 shared x86_64 workers. Its camera and
  filter wheel SDKs are arm64 shared libraries, so on x86_64 the trial linked a stub `.so` for each and
  turned the architecture check in its `CMakeLists.txt` into a message; the tests use the fake SDKs.
  Keep both out of the tree. Its two wrappers' cases are in a second binary,
  `alpacacore_playerone_c_api_tests`, which the weekly job's `playerone` `sdk` row runs on both wrappers and
  the camera listing (see the GPhoto and Player One bullet above, #3577).
- RemoteAlpaca has 2626 mutants and its binary runs about 103 s, so the trial used `--timeout 308400`
  (308.4 s, 3 times the 102.8 s warm-up) and ran the binary with `"~[contract-sweep-guard]"`.
  The run took 791 minutes on 6 shared x86_64 workers, which is above the 360 minutes a hosted job may
  run. The weekly job now splits RemoteAlpaca into shards (#3166).
- Bisque has 888 mutants and needs no SDK (it talks TCP to TheSkyX, and the tests use a fake mount). Its
  binary runs about 159 s, so the trial used `--timeout 475800` (3 times the 158.6 s warm-up). The second
  run took 690 minutes on 6 shared x86_64 workers, more than the 360 minutes a hosted job may run, so
  the weekly job now splits Bisque into shards (#3166). Before #3578, Mull could remove the destructor
  of a temporary `std::function` or `std::string`. Some setters also had a real call variant at the same
  location.
- SynScan has 2286 mutants. The triage run (issue #3214) took 27 h 05 min on 20 shared x86_64 workers, when its
  `[synscan]` cases took over 15 minutes run serially. #3274 made the fakes answer the connect's clock and site
  reads and cut the binary to about 385 s, so it has ten weekly rows (the wire files and nine driver line spans) at
  16 workers: the binary waits on its fakes' virtual time rather than computing, and the runner stays idle at 16.
  32 workers made more false kills (equivalent mutants killed by a case flaking under load). The tests from both
  triages were each proved against their mutant applied by hand. A full run on two arm64 boards then compared
  against the baseline with no new survivor once the last cases it found were fixed or triaged. Its entries are classified `equivalent` (unreachable lines included, with an "Unreachable:"
  reason), `misreport` or `skipped-gap`; count them in the JSON.
- iOptron's iGuider V4L2 wrapper runs in `alpacacore_iguider_v4l2_tests`, which replaces Linux video
  syscalls with a fake that tracks descriptor, stream, and buffer ownership. Its weekly shard builds
  with `_GLIBCXX_ASSERTIONS` to detect out-of-bounds access when a frame's buffer index or length
  check is mutated.
  The other iOptron sources (3861 mutants) have nineteen weekly rows at 16 workers with a 768M cap per
  test run (#3149): the telescope driver in eight line spans of about 220 mutants, the protocol wrapper in five spans
  (the two that hold its five timeouts are smaller), and six rows of the accessory and iGuider camera files.
  A full run on two arm64 boards at 64 workers took 337 and 438 minutes, about 12 to 13 board worker-minutes
  a mutant. `scripts/mutation_baselines/ioptron.json` covers every iOptron row; the local-only
  `manual/ioptron.json` is gone. Each entry was checked on the Mull binary with its mutant switched on. Mutants
  a flaky case killed in one run but not another stay in the baseline (a kill only prints a prune hint, while a
  missing survivor fails the run), so check a prune hint against two runs before removing the entry.
- A vendor with a library that is not installed (Astroasis needs hidapi): unpack the
  Debian packages without installing them, point pkg-config at them, and give the runner the library path.

  ```sh
  mkdir deps && (cd deps && apt-get download libhidapi-dev libhidapi-hidraw0 libhidapi-libusb0)
  for f in deps/*.deb; do dpkg -x "$f" deps/root; done
  D=$PWD/deps/root
  export PKG_CONFIG_PATH=$D/usr/lib/x86_64-linux-gnu/pkgconfig PKG_CONFIG_SYSROOT_DIR=$D
  # cmake as above with -DALPACACORE_ENABLE_ASTROASIS=ON and "-isystem $D/usr/include" added to CMAKE_CXX_FLAGS
  LD_LIBRARY_PATH=$D/usr/lib/x86_64-linux-gnu mull-runner-18 --workers 10 --allow-surviving \
      --ld-search-path $D/usr/lib/x86_64-linux-gnu --reporters IDE --reporters Elements \
      --report-dir mull-report --report-name astroasis ./alpacacore_tests
  ```
- gphoto links the bundled libgphoto2: build it with `scripts/build_bundled_gphoto.sh --destdir <dir>`, pass
  `-DALPACACORE_GPHOTO_STAGE=<dir>` to cmake and put `<dir>/usr/lib/alpacabridge/libgphoto2/lib` on
  `LD_LIBRARY_PATH` (the weekly job installs it into the real prefix instead). Its SDK shard runs
  `alpacacore_gphoto_c_api_tests` on `gphoto_sdk_wrapper.cpp`; the other gphoto shard runs `alpacacore_tests`
  (see the GPhoto and Player One bullet above, #3577).
- QHY's SDK shard runs `alpacacore_qhy_c_api_tests`. The camera and serial driver shards run
  `alpacacore_tests`. Use the compiler settings for your shard from the
  [weekly matrix](../.github/workflows/mutation-weekly.yml). The matrix enables
  `libstdcxx_assertions` only for shards that need to catch invalid container or optional
  accesses in mutated code. The other shards use the default settings.
  Compare their reports with the other QHY shards against `scripts/mutation_baselines/qhy.json`.

## Writing tests

Every driver requires at minimum **8 test cases** and **30+ assertions** using Catch2; cases 3 and 4 come from its `contract_sweep.h` entry, which also covers case 6 in part, and the test file carries case 8 ([testing rules](../.github/instructions/testing.instructions.md)). Tests live in `AlpacaCore/tests/`.

### Required test cases

1. **Device information** — device type, name, unique ID, description, driver version, interface version
2. **Connection states** — initial disconnected, connect/disconnect cycle
3. **Not-connected errors** — every operation while disconnected must throw `AlpacaException` with `AlpacaError::NotConnected` error code
4. **Capability reporting** — all capability properties return valid values without throwing
5. **Device-specific operations** — exposure for cameras, slewing for telescopes, etc.

### ASCOM contract tests (ConformU alignment)

These tests catch the bugs that fail ConformU. They run without hardware and verify that the driver follows the ASCOM Alpaca specification at the error code and state machine level.

All test files use the `require_alpaca_error` helper to verify both the exception type and the specific error code:

```cpp
#include <alpacacore/util/error_handling.h>
#include <functional>

namespace {

void require_alpaca_error(const std::function<void()>& fn, int expected_code) {
    try {
        fn();
        FAIL("Expected AlpacaException");
    } catch (const alpacacore::AlpacaException& ex) {
        REQUIRE(ex.error_code() == expected_code);
    }
}

} // namespace
```

6. **ASCOM error codes** — verify the correct Alpaca error code, not just that it throws. ConformU checks error numbers, not exception messages.

```cpp
TEST_CASE("Vendor Device - ASCOM Error Codes", "[vendor][device][unit]") {
    auto driver = create_vendor_device(0, 0);

    // Not connected must return NotConnected (0x407), not generic DriverException
    require_alpaca_error([&]() { driver->get_right_ascension(); },
                         alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&]() { driver->get_declination(); },
                         alpacacore::AlpacaError::NotConnected);

    // Invalid values must return InvalidValue (0x401)
    require_alpaca_error([&]() { driver->set_target_right_ascension(-0.1); },
                         alpacacore::AlpacaError::InvalidValue);
    require_alpaca_error([&]() { driver->set_target_declination(90.1); },
                         alpacacore::AlpacaError::InvalidValue);
}
```

7. **Value range validation** — invalid inputs must throw `InvalidValue` (0x401), not silently normalize or throw a generic error. Valid values must persist (set then get back).

```cpp
TEST_CASE("Vendor Telescope - Target Coordinate Persistence", "[vendor][telescope][unit]") {
    auto driver = create_vendor_telescope(0);

    REQUIRE_NOTHROW(driver->set_target_right_ascension(12.0));
    ALPACA_REQUIRE_APPROX(driver->get_target_right_ascension(), 12.0);

    REQUIRE_NOTHROW(driver->set_target_declination(45.0));
    ALPACA_REQUIRE_APPROX(driver->get_target_declination(), 45.0);

    // Changing one target must not affect the other
    REQUIRE_NOTHROW(driver->set_target_right_ascension(6.0));
    ALPACA_REQUIRE_APPROX(driver->get_target_right_ascension(), 6.0);
    ALPACA_REQUIRE_APPROX(driver->get_target_declination(), 45.0);
}
```

8. **State machine contracts** — verify that device state follows ASCOM rules without needing hardware.

```cpp
TEST_CASE("Vendor Camera - State Machine Contracts", "[vendor][camera][unit]") {
    auto driver = create_vendor_camera(0, 0);

    require_alpaca_error([&] { (void)driver->get_camera_state(); }, alpacacore::AlpacaError::NotConnected);
    require_alpaca_error([&] { (void)driver->get_is_pulse_guiding(); }, alpacacore::AlpacaError::NotConnected);
    REQUIRE(driver->get_can_abort_exposure() == true);
    REQUIRE(driver->get_can_stop_exposure() == true);
}
```

### What's testable without hardware

Most ConformU checks can be replicated without hardware. The key is knowing which driver operations require a live connection and which don't.

**Testable without hardware (all device types):**
- All error codes (NotConnected, InvalidValue, NotImplemented)
- Capability flags (CanSlew, CanAbortExposure, etc.)
- Device metadata (Name, Description, InterfaceVersion)
- State machine initial state once connected (Idle, not moving, not guiding)
- Unsupported action/method error codes

**Testable without hardware (telescope-specific):**
- Target coordinate range validation and persistence
- Site elevation validation ([-300, 10000] meters)
- Site latitude/longitude range validation
- Alignment mode and equatorial system values
- Tracking rates (non-empty list)
- Axis rate ranges
- Slew settle time validation

**Requires hardware:**
- Actual slew/move/exposure operations
- Position readback (RA, Dec, altitude, azimuth)
- Temperature readings
- Tracking state changes
- Image data capture
- Setting site latitude/longitude values (some drivers require connection)

### Device-type specific contracts

**Camera drivers** must also test:
- `CameraState` and `PercentCompleted` throw `NotConnected` while disconnected, and `CameraState` is `Idle` when connected before the first exposure
- `get_percent_completed_checked()` raises `InvalidOperation` unless `CameraState` is `Exposing` (the shared rule is tested once in `test_device_state.cpp`); add a per-driver case that the camera leaves `Exposing` after a completed and a failed exposure
- The sensor, frame and readout mode properties (the list in `camera_disconnected_reads.h`) throw `NotConnected` while disconnected; the tier 2 contract sweep checks it (#4019)
- `CoolerOn` and `CoolerPower` raise `PropertyNotImplemented` on a camera without a cooler
- `IsPulseGuiding` throws `NotConnected` while disconnected; connected and idle, it is false, or `PropertyNotImplemented` where `CanPulseGuide` is false (#3831, #3922; `check_is_pulse_guiding_without_port()` in `camera_pulse_guide_checks.h`)
- `ImageReady` is false before any exposure (or throws NotConnected)
- `CanAbortExposure` and `CanStopExposure` are reportable

**Telescope drivers** must also test:
- Target RA/Dec range validation with `InvalidValue` error codes
- Target coordinate persistence (set, read back, verify independence)
- Site elevation range [-300, 10000] with `InvalidValue` for out-of-range
- Site latitude/longitude range validation
- `EquatorialSystem` returns a valid value
- `AlignmentMode` returns a valid value
- `TrackingRates` returns a non-empty list
- `SlewSettleTime` is non-negative, negative values throw `InvalidValue`
- Axis rate ranges for all three axes (tertiary should be empty)

**Focuser drivers** must also test:
- `Absolute` and `TempCompAvailable` are reportable
- `IsMoving` is false when idle
- All disconnected operations return `NotConnected` error code

Use `SKIP("reason")` when hardware isn't available. Tag hardware tests with `[hardware]`.

## Building drivers

AlpacaBridge drivers follow a **three-layer architecture**:

1. **Pure virtual interface** (`include/alpacacore/<device>_driver.h`) — already exists for all device types
2. **SDK/Protocol wrapper** (`include/alpacacore/vendor/<vendor>/`) — clean C++ interface wrapping the vendor SDK or serial protocol
3. **Vendor implementation** (`src/vendors/<vendor>/`) — concrete driver using the wrapper

SDK-based drivers (ZWO, QHY, Player One, SVBONY, ToupTek) use an **SDK wrapper**. Protocol-based drivers (iOptron, SynScan, Celestron, Gemini) use a **protocol wrapper**.

Use the [`/driver-build` skill](#driver-build--guided-driver-implementation) for the full interactive workflow — it walks through every step from SDK placement through ConformU validation. See [AGENTS.md](../AGENTS.md) for architecture rules and the [instruction index](agent-instructions.md) for vendor-specific lessons learned.

## Installing a source build as a service

```sh
./install_alpaca_service.sh install    # build + install systemd service
./install_alpaca_service.sh update     # rebuild + restart
./install_alpaca_service.sh uninstall  # remove service
./install_alpaca_service.sh status     # show status
```

`install` and `update` set up the host the same way `build_and_run.sh` does (both source
`scripts/host_setup.sh`): the vendor udev rules, QHY firmware and vendor libraries, and the service
user's `dialout`, `plugdev` and `gpio` groups, creating `gpio` (and `plugdev`) on a stock Debian that
lacks it. The udev rules are installed tightened (`scripts/tighten_udev_rules.sh`, issue #2290): a
vendor rule's `MODE="0666"` becomes `GROUP="plugdev", MODE="0660"`, so only `plugdev` members open the
USB devices. A world-mode rule's own `GROUP` is replaced too (today only `users`, on the ZWO EAF, EFW and CAA rules), so a
future vendor rule that picks a group on purpose loses it. `ALPACA_ADD_DIALOUT=OFF`, `ALPACA_ADD_PLUGDEV=OFF` and `ALPACA_ADD_GPIO=OFF` skip the
group changes. A group change applies to
the service at its next start, which the script does.

For production use, prefer the apt package from [apt.openastro.net](https://apt.openastro.net).

## Dependency graph

GitHub's dependency graph parses the workflow action pins itself, but stops listing them for a workflow file a submitted snapshot names (seen on 2026-10-16 for `ci.yml`, `osv-scan.yml`, `nightly-build.yml` and `release.yml`; the pins came back once the snapshot listed them), so the snapshot lists those workflows' `uses:` pins itself (`pkg:githubactions`, development). `.github/workflows/dependency-submission.yml` also submits, on every push to `main`, a snapshot built by `scripts/dependency_snapshot.py` from `debian/control` (Build-Depends as development, Depends and Recommends as runtime; the first package of an `a | b` alternative; the version from an exact `(= X)` pin, else the candidate `apt-cache policy` reports in the `debian:trixie` image at submission time, so the graph shows what a build installs that day and moves with Debian point releases), the CMake `FetchContent_Declare` entries in `AlpacaHTTP/CMakeLists.txt` (`pkg:github`), the vendored SDKs listed in `scripts/dependency_sdk_versions.json` (`pkg:generic`; `version` is `null` where the tree holds no version), the system packages the installed daemon needs that `Depends` does not name (`RUNTIME_SYSTEM` in the script: systemd, dbus, udev, apt, dpkg, bash, dash and coreutils, each with the file and line pattern that proves the need; versioned from the same `debian:trixie` candidates), and, as development dependencies, the tools `.github/workflows/ci.yml` installs outside `debian/control`: cppcheck, zizmor and PMD at the `ver=` pin in their install steps (`pkg:github`; OSV-Scanner's pin in `.github/workflows/osv-scan.yml` is read the same way, from `WORKFLOW_TOOL_STEPS`), and the tools CI installs from the runner's Ubuntu 24.04 apt at the runner's `apt-cache policy` candidate (Catch2, clang-format, clang-tidy, gcovr, meson, nodejs, shellcheck; `CI_APT_TOOLS` in the script); and the ConformU build `.claude/commands/conformu.md` pins for rig validation (`pkg:github/ASCOMInitiative/ConformU@4.6.0-rc.1`, the GitHub release asset; a pre-release pin carries its `-rc.N`, read from the `/conformu` step 2g line); and every job `container:` image in `.github/workflows/` (`pkg:docker`, e.g. the `debian:trixie` image `release.yml` and `nightly-build.yml` build the published `.deb` in). `--check` fails if a `ver=` pin, an apt tool's install line, the ConformU build line or a `RUNTIME_SYSTEM` evidence pattern can no longer be found, so a reworded step cannot drop an entry silently. The `deb` and `generic` entries document what ships and raise no Dependabot alerts. `${shlibs:Depends}` is resolved only at package build time, so `dependency-submission.yml` downloads the `nightly-build` `.deb` on every push, picks the newest by its `nightlyYYYYMMDDHHMM` stamp (`--newest-deb`, never by full file name, which sorts `5.0.10` before `5.0.9`; a file without a stamp is ignored, and when `.deb` files exist but none has a stamp it exits 1, so the fetch step fails) and passes it with `--deb`: the snapshot then also reports the built package's `Depends` (shlibs resolved, so every library the binary and the vendored `.so` files link) and `Recommends` as runtime, versioned from the same `debian:trixie` candidates, in a manifest whose `source_location` is `debian/rules`. The nightly is built from `main` once a day, so these entries can trail `main` by a day; with no nightly to read (a fork) they are left out with a warning. They are not a separate snapshot because one the nightly submitted against its own commit dropped out of the graph as soon as `main` moved (#1239), and their `source_location` is not `debian/control` because two manifests on one location may replace each other. The `dash` and `coreutils` entries in `RUNTIME_SYSTEM` take their evidence only from the vendored udev rules files `debian/rules` installs (its `:=` and `=` variables expanded; `--check` fails when a `.rules` path uses a `?=`, `+=` or `$(shell ...)` variable or keeps an unresolved `$(VAR)` in a path whose text before the variable is the vendored tree or one of its ancestor directories, instead of skipping it; an unresolved variable after a prefix that cannot lead into it, such as the libgphoto2 stage path, is not vendor evidence), not from every `.rules` file under `AlpacaCore/external/`.

When you add, remove or bump a directory under `AlpacaCore/external/`, edit `scripts/dependency_sdk_versions.json`: an SDK or library goes in `sdks` (path, name, version, where the version came from), a directory of documents or udev rules only goes in `doc_only`. The `static-checks` CI job runs `python3 scripts/dependency_snapshot.py --check` and names the path to add or remove. Run `python3 scripts/dependency_snapshot.py` to print the snapshot; the VM never submits it.

`python3 scripts/dependency_snapshot.py --spdx <file.deb>` writes the same inventory as an SPDX 2.3 SBOM rooted at that built package, with its SHA-256: runtime dependencies come from the package's own `Depends` field (so `${shlibs:Depends}` is resolved there), the vendored SDKs and FetchContent libraries are `CONTAINS`, and Build-Depends are `BUILD_DEPENDENCY_OF`. Runtime and build dependencies carry the version installed in the build environment (`dpkg-query`), so the SBOM records which library versions the `.deb` was built against; a package not installed there stays unversioned. `release.yml` (beta) and `nightly-build.yml` attest that SBOM against the `.deb` they publish, next to its build provenance.

Each `sdks` entry also carries a `sha256` pin: a digest of the git-tracked files under its `path`. After you change an SDK's files, check its `version` and run `python3 scripts/dependency_snapshot.py --pin`; `--check` fails until the pins match. An entry whose folder name carries no version has a `version_from` (a vendored file and a regex); `--check` fails when `version` differs from what that file states. `--spdx` unpacks the `.deb` and requires every file under `/usr/lib/alpacabridge/` and `/usr/lib/firmware/` to be byte-identical to a git-tracked vendored file of a listed SDK (the package skips `dh_strip` and `dh_dwz` for `/usr/lib/alpacabridge/` for this reason); it lists each one in the SBOM with its SHA-1 and SHA-256 under its SDK, and stops with an error naming any file that matches none, except the libgphoto2 bundle under `/usr/lib/alpacabridge/libgphoto2/`, which `debian/rules` builds from the vendored tarball (`BUILT_FROM_VENDORED_SOURCE` in the script; the tarball's SDK entry is still `CONTAINS`-ed). Build-Depends carry the exact version `dpkg-query` reports in the build environment.

## Dependency update checks

`.github/workflows/dependency-updates.yml` runs `scripts/dependency_updates.py` every Monday. Nothing it tracks is a manual check. It reads three sources of entries:

- every `pkg:github` pin in the dependency snapshot (cppcheck, zizmor, PMD and OSV-Scanner at the `ver=` pins in their workflow steps, nlohmann/json, ConformU), against the repository's latest GitHub release, or its highest version tag when it publishes no releases;
- every SDK in `scripts/dependency_sdk_versions.json`, through its `updates` block: `release-page` (the highest version a regex matches on a page: libgpiod, libgphoto2 (the GitHub tags page), QHY, SVBONY, ToupTek, Player One) or `json` (a field of the matching entry in a JSON list: ZWO's SDK endpoint);
- the `documents` list in the same file: the protocol documents and reference sources the drivers are built from, each with a reviewed `baseline`. `github-file` compares the newest commit on an INDI driver file a driver was derived from; `hash` compares the sha256 of a PDF, of the ConformU beta tarball (an unpinned URL that can be replaced in place), or of an HTML page's visible text (scripts, comments and whitespace removed, so the hash only moves when the content does); the ASCOM Alpaca Device and Management API schemas and the Alpaca API Reference page are watched this way too, the schemas by the raw bytes ascom-standards.org serves, CRLF line ends included, so their `baseline` is not the LF-normalized snapshot hash the `ascom-alpaca-protocol` skill pins; `page` compares the highest version a regex matches (Wanderer's dated protocol PDFs, the vendor ASCOM installers the Gemini and Oasis protocols were recovered from). An entry may carry a `note`, printed in the issue the weekly check opens for it: the ConformU beta's note says to adopt and mirror the new beta through `/conformu` before moving the baseline, and to keep the URL on the ASCOM beta download.

`python3 scripts/dependency_snapshot.py --check` (the `static-checks` CI job) keeps this coverage complete as the tree grows. It fails when:

1. an SDK in `sdks` has no `updates` block;
2. a docs-only directory has neither a `documents` entry whose `path` is under it nor a `no_upstream` entry giving the reason (for example the ASIAIR Plus udev rules, written in this repository);
3. a directory under `AlpacaCore/src/vendors/` is not in `vendors`, which maps each vendor to the SDK and document names it is built from (`tracked`) or to a `no_upstream` reason (weewx: a feed the user configures), or `vendors` names an SDK, document or directory that does not exist;
4. a workflow step pins a tool with `ver=` that `CI_TOOL_STEPS` or `WORKFLOW_TOOL_STEPS` does not list.
5. a `system_libraries` entry has no upstream `repo` or no `baseline`.

So a new vendor, SDK, protocol folder or pinned tool cannot merge without an update check, or a stated reason why it has none. Each failure names the file and the entry to add.

Debian, Ubuntu and docker entries are not checked for updates: apt and the image tag already resolve to the newest package when CI builds. The exception is `system_libraries`: libraries a driver links that the build takes from Debian (LibRaw for the gphoto camera driver; libgphoto2 is bundled and tracked as an SDK entry), each with its upstream GitHub repository and a `baseline`: the version Debian trixie ships, or a newer upstream release already reviewed for the driver. An upstream release newer than the baseline opens an update issue that says there is no pin to bump: review what the release adds for the driver (new camera bodies, fixes), then move the baseline to it, even when Debian still ships an older version. The gphoto2 command-line tool, whose bulb sequence the gphoto driver follows, is a `documents` entry with the `github-release` provider.

Every update or document issue ends with a `## Changelog` section when the source has one: the GitHub release notes (quoted in a code block, so an `@mention` or `#123` in them pings no one), a compare link for a tag-only release or a changed INDI file, ZWO's per-SDK update log (`changelog_field`), or a static `changelog` URL from the table (QHY, libgpiod). A changelog that cannot be fetched only drops the section; the issue still opens.

Each newer version opens one issue, "Update <name> <current> -> <latest>" (`dependencies`, `enhancement`, `P4`); a changed document opens "Upstream document changed: <name> <baseline> -> <upstream>" (`dependencies`, `documentation`, `P4`), which closes once a pull request sets its `baseline` to the upstream value after reviewing the change against the driver. A still newer release retitles that issue with a comment instead of opening a second one, and the issue closes itself on the first run that finds the repository at that version. Closing an update issue by hand means "not this version": the check opens no new issue for it until upstream releases a later version or the repository moves to a different version (for example a `Closes #N` pull request that bumped only part of the way). Closing a broken-source issue by hand means "known": no new copy opens while the source stays unreadable, and once it reads again a later break is reported as usual. An open issue for a dependency that leaves the inventory closes on the next run. If an issue call fails (a missing label, a rate limit), the run still handles the other dependencies, lists the failure and exits non-zero. Each page or API request times out after 30 s and a hashed document after 300 s; a timeout, a refused or dropped connection or a corrupt body is a broken source for that entry, never a crash of the run. Issues are found by their `dependencies` label: removing that label from one makes the next run open a duplicate. A large OSV result lists at most 100 findings per summary issue, so the body stays under GitHub's size limit; the rest open the next day's issue. A source that cannot be read (a page that changed, a repository that moved) opens "Update check broken: <name>" (`dependencies`, `bug`, `P4`), so a broken checker is never mistaken for "no update"; it closes when the source reads again. Each issue keeps its state in a `<!-- dependency-updates: {...} -->` comment in its body, so the workflow never commits. Run `GH_REPO=open-astro/AlpacaBridge python3 scripts/dependency_updates.py --dry-run` to print the table and the issue changes without making them (set `GH_TOKEN`: without one, the GitHub commit and tag lookups run into the unauthenticated rate limit); the `static-checks` CI job runs its `--self-test`.

`.github/workflows/osv-scan.yml` runs daily after the nightly build. It installs the nightly `.deb`'s `Depends` into a `debian:trixie` image with `apt-get satisfy`, so every runtime package is at the exact version a user gets, and scans that image with OSV-Scanner, which reads Debian advisories. (The SBOM is not scanned directly: its runtime versions are those of the build environment, not the versions a user installs, and OSV matches exact installed versions.) The workflow then keeps only what AlpacaBridge can act on: findings in the source packages of the `.deb`'s own runtime dependencies (its `Depends`, mapped to Debian source packages with `dpkg-query` in the scan image), without the C/C++ runtime (glibc, gcc-N: every program links it and no application can replace it) and without anything Debian rates `unimportant`. Only direct dependencies count: a library one of them pulls in (OpenSSL or nghttp2 under libcurl, for example) is outside this scope even though the binary loads it. Of those, a finding goes to Security > Code scanning (category `osv-scanner-nightly-deb`) only when it has a `fixed` version in its Debian trixie entry, or when it is Critical (CVSS 9.0 or more) with no fix, since that may call for dropping the dependency rather than waiting for Debian; an unfixed lower-severity finding is left out until a fix lands (code scanning then closes its alert as fixed, and the same fingerprint reopens it the day Debian ships one). The base trixie system's findings (on the first scan, 255 of 298, none with a trixie fix) never reach code scanning. The full unfiltered result (`osv-all.sarif`, `osv-all.json`) is kept for 7 days as each run's `osv-full-results` artifact. If no SARIF result matches the message format the filter reads, or the JSON names packages by binary rather than Debian source name, the step fails instead of reporting an empty result; the artifact is uploaded before both checks. A finding also opens an issue (`dependencies`, `bug`, `P2`, one per scan, listing every new finding with the version that fixes it) only when it is actionable: CVSS 7.0 or more, a `fixed` version in the advisory's Debian trixie (`Debian:13`) entry, and not rated `unimportant` by Debian. One advisory reported through several binary packages of the same source (glibc as `libc6`, `libc-bin`, ...) is one finding. Lower and unscored findings with a trixie fix stay in code scanning only; unfixed non-Critical findings, `unimportant` ones and the base system's are only in the artifact: the base trixie system alone carries hundreds, and a fix for them reaches users through Debian, not through this project. Summary issues carry an `osv2` marker; the first format (`osv`, #1135, which listed unfixable findings) is ignored. The vendored SDKs have no advisory source and are not covered.

## Actions cache pruning

The compiler caches in `ci.yml` and `nightly-build.yml`, and CodeQL's overlay database, are saved under a key that ends in the commit SHA and restored by prefix, which picks the newest cache with that prefix. Only that newest cache can ever be restored, so `.github/workflows/cache-prune.yml` runs after each CI, Nightly Build and CodeQL run on `main` and `stable/**` and deletes every cache that a newer one with the same ref and key prefix has superseded (`scripts/prune_actions_caches.py`, issue #1350). Without it every push added about 2 GB, the repository passed GitHub's 10 GB cache limit and GitHub evicted caches still in use. The prefix is the key up to its 40-hex commit SHA, so each job's prefix is pruned on its own, even one that begins another job's prefix; a key without a commit SHA (the cppcheck build) is never deleted. The pruning keeps one set for each branch, so each set must also stay small: before a job saves its compiler cache, `ccache --evict-older-than 7200s` drops the entries that the build did not use. One set of `ci.yml` caches is then about 1.5 GB. Without that step it grew to 5.6 GB, the sets of `main` and `stable/7.0` did not fit together, and `main` lost its caches (issue #3827). To see what a run would delete: `python3 scripts/prune_actions_caches.py --repo open-astro/AlpacaBridge --dry-run`.

## Packaging

The Debian package is built from the `debian/` directory. It installs:

- Binary at `/usr/bin/alpacabridge`
- Vendor libraries under `/usr/lib/alpacabridge`, and libgphoto2 with its PTP camera driver under `/usr/lib/alpacabridge/libgphoto2` (built from the vendored tarball; the executables find it through an rpath, so the host's own libgphoto2 packages are untouched and still used by other programs, and AlpacaBridge no longer depends on them; [decision 0012](decisions/0012-bundled-libgphoto2.md))
- Configuration under `/etc/alpacabridge`
- Systemd unit `alpacabridge.service` running as the `alpacabridge` system user
- The software-update helper: root-owned oneshot unit `alpacabridge-update.service`, its script `/usr/libexec/alpacabridge/software-update`, and the polkit rule `/usr/share/polkit-1/rules.d/50-alpacabridge-update.rules` that lets the service user start that one unit and the two `alpacabridge-channel@stable`/`@beta` update-channel units (helper `/usr/libexec/alpacabridge/set-update-channel`; see [software-update.md](software-update.md)). `debian/rules` passes only `alpacabridge.service` to `dh_installsystemd` so the helper never gets enable/start/restart snippets.
- The suite-install helper: root-owned oneshot unit `alpacabridge-suite.service` and its script `/usr/libexec/alpacabridge/suite-install`, which installs the missing Ara packages and updates the installed ones. The same polkit rule names the unit, and it is kept out of the snippets the same way ([suite-install.md](suite-install.md)). Its repair unit, `alpacabridge-suite-repair.service`, starts with the board, by a link in the package, and does nothing when no update was cut off.
- The remote access helper: root-owned oneshot template unit `alpacabridge-tailscale@.service`, its script `/usr/libexec/alpacabridge/tailscale` and the key of Tailscale's package server, `/usr/share/alpacabridge/tailscale-archive-keyring.asc`. The same polkit rule names its instances `on`, `off` and `unlink` ([remote-access.md](remote-access.md)). Tailscale itself is not in the package.

### Sanitized build for a rig session

`scripts/build_deb.sh --sanitize` builds an ASan+UBSan package for a hardware session (issue #3430): version `X.Y.Z+asan`, our own code at `-O1 -g` with `-fsanitize=address,undefined` and `-fsanitize-recover=address` (without it an ASan finding ends the process whatever `halt_on_error` says), the binary unstripped and no dbgsym package. The vendor SDKs and the bundled libgphoto2 are not instrumented. The package also installs the drop-in `/usr/lib/systemd/system/alpacabridge.service.d/asan.conf` (`debian/alpacabridge-asan.conf`), which writes the reports to `/var/log/alpacabridge/asan.<pid>` and `ubsan.<pid>` and keeps the server running after a finding. The normal package does not have this file. The script refuses `--sanitize` under GitHub Actions, so a sanitized `.deb` is never published; `scripts/test_build_deb.sh` (a `static-checks` step) checks that refusal.

1. Build on an arm64 Debian 13 host: `scripts/build_deb.sh --sanitize`. Record the commit SHA and the md5 of the binary: `dpkg-deb --fsys-tarfile ../alpacabridge_<VERSION>+asan_arm64.deb | tar -xO ./usr/bin/alpacabridge | md5sum`.
2. Check that the rig kernel can host ASan, a 48-bit address space, not 39-bit ([failure 0010](failures/0010-rpi4-asan-39-bit-va.md)): `alpacabridge --version` must print the version, not `AddressSanitizer: CHECK failed`.
3. Install it: `sudo apt install ./alpacabridge_<VERSION>+asan_arm64.deb`, then `systemctl cat alpacabridge` lists `asan.conf` and `systemctl show alpacabridge -p Environment` shows both options.
4. Run the session:
   - ConformU on each attached camera, focuser and mount (ASI120, ASI533, EAFN, EQMOD, gphoto). Use a bare mount for the telescope run, as AGENTS.md requires.
   - Unplug a camera's USB during an exposure, then plug it back in.
   - Disconnect the mount during a slew. Stop the service during an exposure: `sudo systemctl stop alpacabridge`. A stop that ends `main` normally is also when LeakSanitizer reports.
5. Collect the logs: `sudo tar czf asan-session.tgz /var/log/alpacabridge /var/log/AlpacaBridge` and `journalctl -u alpacabridge --since <session start> > journal.txt`. An empty `/var/log/alpacabridge` means no finding. Each distinct finding becomes its own `bug` issue with the stack trace. A leak reported only inside a closed SDK library gets a `leak:` line in `scripts/lsan_suppressions.txt`, and on the rig you add `LSAN_OPTIONS=suppressions=<path on the rig>` to the drop-in yourself (the shipped drop-in sets no `LSAN_OPTIONS`); a leak through our own code is fixed, never suppressed.
6. Go back to the normal package: `sudo apt install --allow-downgrades ./alpacabridge_<VERSION>_arm64.deb`, or the apt release. `X.Y.Z+asan` sorts above `X.Y.Z`, so apt does not replace it by itself until a newer version is released.

## Scheduled run failures

`.github/workflows/scheduled-failure.yml` runs after each scheduled or manually dispatched run of Nightly Build, CodeQL, OSV scan, Dependency updates, Link check, APT install check, ConformU fake, Lock closed threads, Stale, OpenSSF Scorecard and Mutation testing (weekly) on `main` (issue #1352). A failed, timed-out or never-started run opens one issue for its workflow (`Scheduled run failing: <workflow>`, labels `bug`, `P3` and `needs-triage`), or adds a comment with the run link when that issue is already open; the next successful run of that workflow closes it, unless one of that run's jobs was skipped (a Nightly Build run whose `check` job found the tag already at `HEAD` skips the build and the suite, so it does not show that the failure is fixed). A run that GitHub ends as cancelled because a job passed its `timeout-minutes` counts as timed out; the script reads the job's annotations to tell it from a cancel by a person, which changes nothing. The issue is found by the `<!-- scheduled-run: ... -->` marker in its body, so it can be retitled or relabelled. The rules are in `scripts/scheduled_run_issue.py`; to see what it would do for a run: `WORKFLOW_NAME="Nightly Build" CONCLUSION=failure RUN_URL=<url> HEAD_SHA=<sha> EVENT=schedule GH_REPO=open-astro/AlpacaBridge python3 scripts/scheduled_run_issue.py --dry-run`.

## Link check

`.github/workflows/link-check.yml` runs every Monday (06:41 UTC) and on manual dispatch (issue #1362). It checks the links in the repository's Markdown files with [lychee](https://github.com/lycheeverse/lychee) in two steps: relative links with `--offline`, then `http(s)` links, where HTTP 200, 206 and 429 count as alive; requests to one host go at most two at a time and one second apart, and a failed request is retried up to three times starting 10 s later, because github.com answers a burst of page requests with 503 (#3022); external results are cached in `.lycheecache` for 14 days, failures are never cached. A broken link fails the run and is listed in the job summary; the external step runs even when the offline one failed, so one run shows both. Link-check is one of the workflows `scheduled-failure.yml` watches, so a failing run opens the tracked `Scheduled run failing: Link check` issue and the next green run closes it. It is not a pull request check, because external hosts are flaky. `CHANGELOG.md` and `changelog.d/` are skipped: old entries are a record, and a fragment's links are relative to the repository root, where it lands in `CHANGELOG.md`. A host that cannot be checked (login only, blocks bots) goes in `.lycheeignore` with a comment line giving the reason. To run it locally with [lychee installed](https://lychee.cli.rs/guides/getting-started/): `lychee --offline --exclude-path CHANGELOG.md --exclude-path changelog.d './**/*.md' '.github/**/*.md' '.claude/**/*.md'`, and the same without `--offline` (add `--accept 200,206,429`) for the external links.

## APT install check

`.github/workflows/apt-install-check.yml` runs every day (07:17 UTC) and on manual dispatch (issue #1360). In a `debian:trixie` container on the arm64 runner it does what a user does:

1. It downloads `README.md` at the commit the run started from and cuts out the three fenced `sh` blocks of the Installation section (the section ends at its first `<details>`). The step prints them, then runs them as written with `bash -eo pipefail`: fetch the keyring, add the sources line, `apt update`, `apt install alpacabridge`. The workflow holds no copy of these commands, so a README that drifts from the real repository fails the run. The extraction itself also fails when the section does not have exactly three blocks, or they do not mention `apt.openastro.net` and `apt install alpacabridge`. The image has no `sudo`, `curl` or `gpg`, so an earlier step installs them, an apt `Assume-Yes` setting answers the prompt of the README's `apt install` (it has no `-y`), and a `policy-rc.d` keeps the package from starting its service without an init system.
2. It compares the installed package version with the newest stable GitHub Release (`/releases/latest`, which skips drafts and prereleases, read with `curl` and the job's `GITHUB_TOKEN`, `contents: read`). A tag is `vX.Y.Z` and the package version is `X.Y.Z`, so the leading `v` is dropped and the two strings must be equal. On a mismatch the run fails when the Release is more than 24 hours old, and passes with a notice when it is younger, because the repository is updated after the Release is published.
3. It runs `ldd` on the installed binary and fails on any `not found`. When the installed version is 5.1 or later (`dpkg --compare-versions ge 5.1~`, so 5.1.0~beta1 counts) it also runs `timeout 30 alpacabridge --version` and requires the output to equal the package version. The `--version` option came with #1170 on main only: release 5.0.0 and any 5.0.x patch cut from `stable/5.0` lack it, so on them the call would start the server and never return.

`/releases/latest` is the newest published release, so a patch release on an older stable line would be compared with a higher apt version and fail after 24 hours; the release process does not do that today. The `beta` component of the repository is not checked. A failing run opens the tracked `Scheduled run failing: APT install check` issue through `scheduled-failure.yml`, and the next green run closes it. It is not a pull request check: a PR changes neither the repository nor a published Release. To see the commands it will run, extract the block locally from `README.md` with the `awk` program in the "Extract the install commands" step.

## Issue labels

`.github/workflows/issue-labels.yml` runs when an issue is opened, reopened, labeled or unlabeled (issue #1361). Every issue should carry a type, a priority and a size label; the labels in each group are `GROUPS` in `scripts/check_issue_labels.py`, their one owner. An open issue missing any of the three gets one comment naming the missing groups; the comment is edited in place as labels change and deleted once all three are set. The workflow also keeps the triage state: an open issue with none of the [triage labels](agents/triage-labels.md) gets `needs-triage`, which is removed when another state is set; that page lists the issues that are exempt, `wayfinder:*` planning tickets among them. It changes no other label and never closes an issue, leaves closed issues alone (a comment left when an issue is closed is updated if it is reopened), and posts no comment on issues opened by a bot or labelled `dependencies` or `github_actions`. The comment is found by its `<!-- issue-labels -->` marker, and only a comment written by `github-actions[bot]` counts. The two issue templates pre-fill `bug` and `enhancement`. The rules are in `scripts/check_issue_labels.py` (the `static-checks` CI job runs its `--self-test`); to see what it would do for an issue: `ISSUE_NUMBER=<n> AUTHOR_LOGIN=<login> AUTHOR_TYPE=User GH_REPO=open-astro/AlpacaBridge python3 scripts/check_issue_labels.py --dry-run`.

## Locked closed threads

`.github/workflows/lock-threads.yml` locks every issue and pull request that has been closed with no activity for 14 days, so a new report goes into a new issue rather than a comment on an old merged PR (a 5.0.2 regression was reported on merged PR #1100). It runs every six hours and on dispatch, through `dessant/lock-threads`, with the lock reason `resolved`; collaborators can still comment on a locked thread. Threads closed from 2026-11-10 on get a comment pointing at a new issue; the backlog closed before that date is locked without a comment, so its subscribers are not notified. `scheduled-failure.yml` watches it by workflow name. To unlock one thread: `gh api -X DELETE repos/open-astro/AlpacaBridge/issues/<n>/lock`; a comment on it afterwards resets the 14 days.

## Stale issues and pull requests

`.github/workflows/stale.yml` runs every day (04:37 UTC) and on dispatch (issue #1363). The policy for contributors:

- An issue with no activity for 30 days gets the `stale` label and one comment. The comment names the reporter and gives the date the issue will be closed. If there is still no activity on that date, 30 days later, it is closed as not planned.
- Activity on an issue is any event on it (a comment, an edit, a label change, an assignment, a reopen), and also a mention in a pull request or in another issue. An open pull request that mentions the issue keeps it active for as long as that pull request itself moves.
- A pull request with no activity for 30 days is labelled `stale` with a comment, and closed 14 days later. A draft pull request is labelled but never closed.
- Any activity after the mark removes the `stale` label and starts the count again, so a comment saying the thread still matters is enough to keep it open.
- Issues and pull requests labelled `P1`, `P2`, `on hold`, `testing` or `safe-to-review` are never marked.

Issues are handled by `scripts/stale_issues.py`, because `actions/stale` reads only an issue's `updated_at`, which GitHub does not change for a mention. It changes at most 30 issues in one run, and a failed read of GitHub fails the run before anything is changed. To see locally what it would do: `GH_REPO=open-astro/AlpacaBridge python3 scripts/stale_issues.py --dry-run`.

Pull requests are handled by `actions/stale`, which reads `updated_at`.

The daily run is live for both. A run by hand is a dry run for both unless you clear its `dry-run` box: the run log lists what it would mark and close, and nothing is changed. `scheduled-failure.yml` watches the workflow by name.

## OpenSSF Scorecard

`.github/workflows/scorecard.yml` runs [OpenSSF Scorecard](https://github.com/ossf/scorecard-action) every Monday (06:29 UTC), on every push to `main` and on dispatch from `main` (issue #1364). It scores the repository's supply-chain practices (branch protection, pinned actions, token permissions, signed releases, dangerous workflows and more) and uploads the result as SARIF to the Security tab's Code scanning, next to CodeQL. Results are not published to the public Scorecard API (`publish_results: false`), so there is no public score badge; turning that on needs `publish_results: true` and `id-token: write` on the job. It runs on `ubuntu-latest` because the action's Docker image is built for amd64 only. It does not gate merges. `scheduled-failure.yml` watches it by workflow name.

## Authored code badge

The README's `Authored code` badge shows `authored-lines.svg` from the `badges` branch (issues #2079, #2739). `.github/workflows/authored-lines-badge.yml` writes it on every push to `main`: `python3 scripts/check_docs_drift.py --badge-json` counts the non-blank lines of tracked first-party code with the rules docs-drift check 25 owns and writes `authored-lines.json`, and `--badge-svg-url` turns that into the [shields.io static badge](https://shields.io/badges/static-badge) URL whose SVG the workflow saves next to it. `--badge` prints the count, the JSON, that URL and the README line. The README does not use the shields.io endpoint badge: GitHub's image proxy timed out (504) on it (#2739). The README holds no number, so a pull request never has to update it, and check 25 fails only when the README line stops pointing at the SVG or the count falls below its floor. The `badges` branch holds those two files; the workflow creates it on its first run.

## Releases

The only install channel is the OpenAstro APT repository ([apt.openastro.net](https://apt.openastro.net)). See the [installation and update instructions](../README.md#installation). Every version published there is also marked in this repository so a shipped build has a name:

- A git tag `vX.Y.Z` on the merge commit that carried the release (the `VERSION` file, the README badge, and the dated CHANGELOG heading all agree at that commit).
- A GitHub Release for that tag, created automatically by `.github/workflows/release.yml`. Its notes are the plain-language `docs/releases/X.Y.Z.md` (falling back to the version's CHANGELOG section). Every Release, stable or beta, also carries the arm64 `.deb` and the `alpacabridge-dbgsym` debug-symbols package, each with a `.sha256`, built by the same workflow in a Debian trixie container and named with the tag spelling: `alpacabridge_X.Y.Z_arm64.deb` for a stable release, `alpacabridge_X.Y.Z-beta.N_arm64.deb` for a beta pre-release (`vX.Y.Z-beta.N`), so testers can install a named beta with `sudo apt install ./alpacabridge_X.Y.Z-beta.N_arm64.deb` ([beta channel](beta-channel.md)). The apt repository re-hosts these assets by name, so `release.yml` keeps the names fixed. The `.deb`, like each nightly's, also gets a signed build provenance attestation and an SPDX SBOM attestation, listed under the repository's Actions > Attestations.

Releases v3.0.0 through v4.1.0 were published before `release.yml` built a `.deb`. `.github/workflows/release-backfill.yml` (manual dispatch, `gh workflow run release-backfill.yml -f tag=vX.Y.Z`) rebuilds one tag's `.deb` and `alpacabridge-dbgsym` from that tag's source in the same `debian:trixie` container, attaches them with their `.sha256` files under the same names and gives them a build provenance attestation. It refuses a tag with no Release or a Release that already has the `.deb`, and adds no SBOM, notes or apt publish. The build uses that day's trixie packages, so a backfilled package's `Depends` can be newer than a build on the release date would have been.

To cut a release or a beta, run `/bump-release` (Claude Code skill, `.claude/commands/bump-release.md`). It does the whole flow: writes `VERSION`, updates the README badge and device count, assembles the changelog fragments into a dated CHANGELOG section, writes plain-language notes to `docs/releases/X.Y.Z.md`, opens and merges the release PR, tags the merge commit, and verifies the Release. By hand the same steps are:

1. On a `release/X.Y.Z` branch: write `VERSION`, update the README badge line, run `python3 scripts/changelog_fragments.py --release X.Y.Z --date <today>` (it writes the dated CHANGELOG section and deletes the `changelog.d/` fragments), and write `docs/releases/X.Y.Z.md` for the people who will not read the CHANGELOG (what changed, what to do, no issue numbers or code names).
2. Merge the PR.
3. Tag the merge commit and push the tag:

```bash
git checkout main && git pull
git tag -a vX.Y.Z -m "Release X.Y.Z"
git push origin vX.Y.Z
```

The Release body is `docs/releases/X.Y.Z.md` with a link to the CHANGELOG section appended; when no notes file exists the CHANGELOG section itself is used. The workflow refuses a tag whose version does not match `VERSION`, or whose CHANGELOG section is missing or still `UNRELEASED`, so a tag can never publish notes for an uncut release. Preview the CHANGELOG notes locally with `scripts/changelog_section.py X.Y.Z`.

Betas and hotfixes follow the stable-branch flow in [beta-channel.md](beta-channel.md): `/bump-release` cuts from `main` only to create `stable/X.Y` and its first beta; every later beta, the stable release and hotfixes are cut on `stable/X.Y`, and each is merged back into `main` with a merge commit. A beta tag `vX.Y.Z-beta.N` publishes a GitHub pre-release from `docs/releases/X.Y.Z-beta.N.md` and needs no dated CHANGELOG section.

Testers who need an unreleased build still build from source or use `/deploy-remote-test`; commits between tags report the last released version.

## Further reading

- [Architecture](architecture.md) — system design, three-layer pattern, component overview
- [Troubleshooting](troubleshooting.md) — common build and runtime issues
- [AGENTS.md](../AGENTS.md) — AI driver development guide; vendor-specific notes are indexed in [agent-instructions.md](agent-instructions.md)
- [SUPPORTED-DRIVERS.md](../SUPPORTED-DRIVERS.md) — ConformU-validated driver matrix
- [ASCOM Alpaca API Specification](https://ascom-standards.org/api/)
- [ConformU](https://github.com/ASCOMInitiative/ConformU) — official conformance testing
