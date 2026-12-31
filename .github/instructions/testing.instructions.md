---
applyTo: "AlpacaCore/tests/**,AlpacaHTTP/tests/**,AlpacaCore/conformu/**"
---

## Tests, fakes and ConformU

Shared rules for every vendor, moved from `AGENTS.md` (which keeps the core rules
and routes here) and, for the QHY `before_call` exception, from the ci-gates rules.
A rule that applies to a second vendor belongs in the matching shared file, not in a
vendor file.

## Testing Requirements

Related failure: [Release builds disabled HTTP assertions](../../docs/failures/0004-ndebug-disabled-http-assertions.md).

- Non-trivial code must have unit tests under `AlpacaCore/tests/` or `AlpacaHTTP/tests/`.
- Build driver targets and test targets together.
- Tests should be runnable via `run_all_tests.sh`.
- Preferred test naming:
  - `test_<component>.cpp`
  - `test_<vendor>_<device>.cpp`
- Use tags to separate unit/integration/hardware behavior when applicable.
- Use Catch2 macros (`REQUIRE`, `CHECK`, `CHECK_THROWS_AS`, etc.) via the `catch2_compat.h` header.
- **AlpacaHTTP hand-rolled tests must not use `assert()`.** The AlpacaHTTP tests (`test_routing`, `test_json`, `test_config`, `test_discovery`) are plain `int main()` programs, not Catch2. They use the always-on `EXPECT()` macro from `AlpacaHTTP/tests/test_assert.h`. Never use `<cassert>` `assert()` there: it is compiled out under `-DNDEBUG` — which Release, `debian/rules`, and the shipped `.deb` all define — so an assert-based check silently does nothing in an optimized build. Worse, an `assert(side_effecting_call())` (e.g. `assert(request.parse(...))`) means the call itself never runs under `NDEBUG`, so the test exercises nothing and can crash on the resulting empty state. `run_all_tests.sh` and CI build *without* `NDEBUG`, so this class of bug hides until someone builds Release. `EXPECT()` evaluates its expression exactly once and aborts on failure regardless of build type.

### New test cases name their falsifying mutation

A test case that has never failed pins nothing. Every case a PR adds or renames is listed in the PR body in a `## Falsified by` section after `## What Changed`, one line each: `- "<case name>": <path>:<line> <change>`, where `<path>:<line>` is production code (under `AlpacaCore/src`, `AlpacaCore/include`, `AlpacaHTTP/src`, `AlpacaHTTP/include` or `AlpacaHTTP/web`) and `<change>` (at least three words) is the one edit that makes the case fail. A test-helper path is accepted only when the case is about the helper (`Fake*`, `PtyPair`, `StressCallGuard`, `[stress-guard]`, `[driver_rig]`). New means a Catch2 registration macro, a `test('...')` in `AlpacaHTTP/tests/web/`, or a top-level block of `main()` or of a `run_<name>()` runner in an AlpacaHTTP hand-rolled test that opens with `// case: <name>`, whose name is absent from that file at the merge-base, unless the base declared it in a file that no longer does (a moved case); a renamed case is new. A hand-rolled file whose `main()` is flat (no scoped `    {` blocks) never produces a new case. A merge-down PR (head `merge-down/X.Y-to-<main|X.Z>` against that base, adding no commit that is not already on `stable/X.Y`; `scripts/merge_down.py`, `docs/beta-channel.md`) is exempt: its cases were listed on the fix PRs that landed them on `stable/X.Y`. `scripts/check_falsified_by.py` checks the shape only (`--self-test` covers the parser); the review chain applies the mutation and confirms the case fails. A PR that adds or renames no case writes one `- None: <reason>` bullet under the heading (for example `- None: docs-only change`); the checker reads it as no cases, and refuses it beside a case line. The section is in `.github/PULL_REQUEST_TEMPLATE.md`, so `scripts/check_pr_template.py` fails a body that drops it or writes a bare `None`.

### Measure line coverage before pushing

`scripts/coverage.sh` builds a coverage tree the way CI's coverage job does (`--coverage -O0 -g`,
`-fprofile-update=atomic` through compiler wrappers, CI's gcovr excludes and filters) and writes the per-file table
to `<build-dir>/coverage.txt` and the gcovr JSON to `<build-dir>/coverage.json`. It needs `gcovr` (apt). Use a new
build directory, or one the script made: CMake caches the flags of the first configure. A second run there rebuilds
incrementally and clears the old counters. For one vendor:

```sh
scripts/coverage.sh --filter 'AlpacaCore/src/vendors/astroasis/' \
    --test 'AlpacaCore/tests/alpacacore_tests "[astroasis]"' AlpacaHTTP/build-cov-astroasis \
    -- -DALPACACORE_ENABLE_ALL_VENDORS=OFF -DALPACACORE_ENABLE_ASTROASIS=ON
```

To see what CI's coverage ratchet will report, compare the JSON with a `main` push run's `coverage` artifact:
`gh run download <run id> --repo open-astro/AlpacaBridge -n coverage -D /tmp/main-cov`, then
`python3 scripts/coverage_ratchet.py --base /tmp/main-cov/combined-raw.json --pr <build-dir>/coverage.json --only '<the files the run is about>'`.
The local run counts only the test command it is given, while CI merges the AlpacaCore and AlpacaHTTP suites of
every vendor, so a run of part of the suite reaches less shared code (hence `--only`). The build hosts' gcc 14
(Debian trixie) and CI's gcc 13 (Ubuntu 24.04) can count a line more or fewer in a file (the Astroasis focuser
driver: 176 lines locally, 175 in CI), so compare a local run with another local run (the base commit, then your branch) when exact counts matter. The PR's CI report
(all vendors, three shards merged) is the record; the [CI gates rules](ci-gates.instructions.md) say what the ratchet
enforces.

### Required Test Cases for Every New Vendor Device Driver

Every new driver **must** ship with at least the following 8 unit test cases, plus the config round-trip test (case 9). Use the existing tests (e.g. `test_svbony_camera.cpp`, `test_gemini_focuser.cpp`) as reference.

Cases 3 and 4 are satisfied by the driver's registry entry in `contract_sweep.h`: the tier 1 contract sweep (`test_contract_sweep.cpp`) runs the NotConnected codes, the unsupported `Action` and `Command*` codes, and the error vocabulary of those calls for every entry. It covers case 6 only in part: InvalidValue before NotConnected on its static out-of-range probes, while disconnected, and an entry with no such probe registers no such case and states why in `no_invalid_probe_reason`; a guard case fails when a tier 1 case is registered with an empty probe list. It does not cover case 8: no sweep case calls a device-specific member the driver does not support. The per-file minimum is therefore cases 1 (Defaults), 2 (Device metadata, the strings only the vendor file knows), 5 (device-specific), 6 (the range checks the sweep's probes do not reach), 7 (state machine), 8 (unsupported members) and 9 (config round-trip). A vendor file may still carry 3 or 4 for a driver whose entry has an exception, and says why in a comment. Cases 3, 4 and 6 below describe what the sweep, or that file, must assert.

Shared test helpers live in `AlpacaCore/tests/driver_rig.h` (namespace `alpacacore::test`): `require_alpaca_error(fn, code)`, `error_code_of(fn)` (the Alpaca code `fn` throws, `0` when it returns, any other exception propagates; an optional `std::string*` receives the message), `worker_code_of(fn)` (the same, but on a worker thread a non-Alpaca exception returns `-1`; never call it on the test thread), `timed(fn)`, `parse_timestamp(text)`, `time_stamp_of(state)`, `tick(clock, period, bound)` (advance the fake clock one period and wait until the poller is parked again), `connect_and_park(driver, clock, bound)` (connect, then wait for the poll to park), `Latch` (defined in `connect_hold_gate.h`, so a fake built without Catch2 can use it; a test seam blocks on it, for at most 20 s real time, until the case releases it; `wait_entered()` waits up to 20 s, or the bound it is given, for a thread to reach it), `CaseLogSink` (a log sink for one case that sees each message on the thread that logs it and may block or throw there; the sink and level before it are restored), `CaseWatchdog(bound)` (aborts the process when the case is still running past `bound`, so a case that a Mull mutant hangs crashes instead of costing a timeout of ten runs; a passing case never reaches it), `join_or_abort(worker, done, clock, step)` (steps the fake clock until `done` holds, then joins the worker; fails and aborts the case when the worker never returns, instead of hanging in `join()`), `step_until(clock, done, options)` (steps the fake clock until `done` holds; see below), `step_until_disconnected(clock, driver)` (after a dropped link: steps until Connected reads false, and accepts that the poll loop can end at any time), `returns_within(bound, call, prepare, stall)` (a tight real-time limit on a call: repeats a slow try up to five times, since a busy host only makes a call slower), `one_good_try(attempt)` (up to five tries of another check a busy host can miss; each try builds its own fake, link and driver, since what a missed try left behind can make the next one good although the code is wrong), `CountedBodies` (a counting thread factory for a spawn seam; `ended()` waits until each body has returned) and `wait_until(pred, bound)` (polls `pred` every 1 ms of real time and returns whether it held within `bound`, 20 s by default; a passing wait returns at once, and a case that asserts something must not happen passes its own short bound). A wait-first variant, which waits for a waiter before the advance and does not wait for the poller to park again (`step` in `test_skywatcher_snapshot.cpp`, `tick` in `test_zwo_mount_identity.cpp`), stays in its file. A test file includes it and never defines its own copy, under any name, and a helper two files need goes there. The rule covers copied helpers: a timestamp parse written inline in a test body (for example in `test_celestron_focuser.cpp`, `test_zwo_telescope.cpp`) is not one, and moves to `parse_timestamp` when its test changes. `wait_until` is the one predicate wait: no test file other than `driver_rig.h` defines a free function named `wait_until`, `eventually`, `wait_for`, `spin_until` or `wait_until_true` that takes a predicate (`scripts/check_docs_drift.py` check 32, which reads free functions only); a local lambda of one of those names (the `wait_for` lambdas in `test_touptek_fake_sdk.cpp` and `test_altair_camera.cpp`) moves to `wait_until` when its test next changes, and so does an inline `for (... && !cond ...)` spin loop moves to `wait_until` when its test next changes. It waits for another thread to reach a state, never for a driver timer: a driver timer goes through the fake clock (decision 0005 rule 2, below). A helper that adds a check of its own (message text, a label, a choice of codes) or swallows an error (`elapsed_of` in `test_touptek_focuser.cpp` and `time_of` in `test_touptek_fake_sdk.cpp`, each a `timed` that drops the `AlpacaException`) may stay in its file; a copy that only returns the code a call throws is neither, and is `error_code_of` (on a worker thread, where an escaping exception ends the run, it is `worker_code_of`, unless a catch-all already wraps the thread body, as in `test_onstep_getter_locks.cpp` and `test_skywatcher_getter_locks.cpp`); `camera_percent_cooler_checks.h` keeps its `require_error_code` until the per-file cases the sweep covers move to it. A test of a driver whose Adoption row in [decision 0005](../../docs/decisions/0005-task-clock.md) is `adopted` waits through the fake clock (`wait_for_waiters`, `advance`), never `std::this_thread::sleep_for`; a sleep that stays carries a comment naming the real-time thing it waits for. The rule is rule 2 of decision 0005, which owns it. `wait_for_waiters(n)` counts every waiter, so it cannot tell the task under test from a thread that is always parked on the clock (a driver's status poll): a case that steps a task through its wait names the task's thread with `wait_for_waiter_thread(id, bound)` first, the thread taken from the driver's spawn seam (`start_ra_pulse_parked` in `test_synscan_async_slew_failure.cpp`). A case with no spawn seam takes `task_start_count()` before the command and calls `wait_for_started_tasks(starts, count, bound)` after it, which waits until each `util::AsyncOperation` body started since then waits on the clock; `wait_for_wait_count()` also counts the next wait of a body that already ran. `step_until` is the one way to step virtual time until a predicate holds (#3777): it moves the clock only when every thread the clock knows is parked on it again, so a case names no waiter count, and it returns `done()` after `limit` (60 s) of virtual time, or when the clock does not go quiet before a step or what a step woke does not park again, each within `rendezvous` (2 s) of real time. The clock knows a `util::AsyncOperation` body from its start, but a thread the test itself started only from that thread's first wait, so a case starts a blocking call with `async_on_clock(clock, fn)`, or calls `wait_for_caller(clock, id, returned)` after starting its own thread and checks its result (false: the caller neither parked nor returned, and `async_on_clock` fails the case for it), before it steps; a case that keeps another thread off the clock on purpose passes the id of the thread it steps as `on_thread`. A spawn seam that drops the body it is given creates its thread with `FakeTaskClock::spawn_without_body()`, never a plain `std::thread([] {})`: the driver announces the seam's thread to the clock, a thread that runs no body never waits there, and `wait_for_quiescent()` then stays false for the rest of the case (#3784). `wait_for_quiescent()` runs each registered wait's predicate on the test thread under that waiter's mutex, so a predicate has no side effects and takes no other lock. No test file defines its own copy of `step_until`, under any name, whether its loop calls `advance()` itself or reaches it through another function of the file (`scripts/check_docs_drift.py` check 33; a wrapper that only fixes options is not one); the wall-clock pumps in `skywatcher_fake_clock.h`, `step_pump_until` in `test_skywatcher_motion_limits.cpp`, and `pump_until` in `test_qhy_camera.cpp` (its cases hold a worker in an SDK call, off the clock), are paced by real time and are exempt. A case that pins an interleaving keeps the clock's own calls. Tests written before their driver moved onto the clock still sleep (for example `test_skywatcher_motion_limits.cpp`, `test_qhy_camera.cpp`, `test_bisque_telescope.cpp`; gphoto in #1587); a change to the driver-timer waits of such a test moves them onto the fake clock.

A case that must act inside a held connect (the #1757 "a Disconnect during a connect returns at once" cases) holds it with `ConnectHoldGate` (`AlpacaCore/tests/connect_hold_gate.h`), never with a timed hold or a timed opener thread, and waits for `wait_entered()` before it acts. A fake's connect-hold knob calls `connect_hold(d)`, which sleeps `d` with no gate alive and otherwise waits for the test's `release()` (at most `ConnectHoldGate::kCap`). Without the entry wait, a Disconnect recorded before the connect thread reaches the hold drops the connect at the driver's first cancel point; without the gate, a timed hold can end in a scheduler pause. Either way a correct driver fails on a loaded runner. The cap keeps a driver whose disconnect joins the connect failing its timing check instead of deadlocking.

A case that must act between a getter's read of a latched link loss and its re-check under the I/O or state lock (a Disconnect and a Connect that finish there own the verdict, and the old loss must not close the new port) holds the getter with `hold_in_link_loss_gap(getter, in_gap)` in `driver_rig.h`, over the `util::link_loss_recheck_gap()` seam in `serial_link.h`, a no-op unless a test installs it (#3808). Each site the helper holds (the six #3808 re-checks) calls the seam right before it takes the lock; a re-check of another shape has no seam yet.

1. **Defaults** `"<Vendor> <Device> Driver - Defaults"` `[<vendor>][<device>][unit]`
   - Create driver with device number 0.
   - `REQUIRE` device type, device number, and `get_connected() == false`.
   - `CHECK` the default device name.
   - `CHECK` any static capability flags (e.g. `get_can_abort_exposure`, `get_can_reverse`, `get_absolute`).

2. **Device metadata** `"<Vendor> <Device> Driver - Device metadata"` `[<vendor>][<device>][unit]`
   - Create driver with a non-zero device number (e.g. 3) so `get_unique_id()` is distinguishable.
   - `CHECK` all of: `get_device_number`, `get_description`, `get_driver_info`, `get_driver_version`, `get_interface_version`, `get_unique_id`.
   - String values must match the implementation exactly — read the driver source to get the correct strings.

3. **Not connected throws / Disconnected behavior** `[<vendor>][<device>][unit]`
   - Verify that operations requiring a live connection throw `alpacacore::AlpacaException` (or return safe defaults where the driver explicitly does so — document why in a comment).
   - Cover the device's primary operations (e.g. for cameras: `get_gain`, `start_exposure`, `get_image_array`; for telescopes: `get_right_ascension`, `get_tracking`, `slew_to_target_async`).

4. **Unsupported actions** `[<vendor>][<device>][unit]`
   - `CHECK` `get_supported_actions()` is empty (unless the driver defines actions).
   - `CHECK` `can_action("anything") == false`.
   - `require_alpaca_error` with `ActionNotImplemented` (0x40C) for `action()`, and with `MethodNotImplemented` (0x400) for `command_blind()`, `command_bool()`, `command_string()` (unless the driver implements command pass-through: a pass-through driver checks the connection first, so disconnected it throws `NotConnected` (0x407), and the test asserts that instead) — the codes case 8 and the [exception table](ascom-contract.instructions.md#ascom-exception-vocabulary-pick-the-right-one--conformu-checks-it) require. A bare `CHECK_THROWS_AS(..., AlpacaException)` passes for any error code, so it cannot catch the wrong one.

5. **Device-specific behavior** — at least one test covering behavior unique to the device type:
   - Cameras: sub-exposure support (`get_sub_exposure_duration` / `set_sub_exposure_duration` throw if unsupported).
   - Telescopes: target coordinate validation, axis rate ranges.
   - Focusers: `get_absolute`, `get_temp_comp_available`, device state telemetry.
   - Filter wheels: names/offsets defaults, invalid position handling.
   - Switches: `get_max_switch`, invalid switch ID handling.
   - Rotators: `get_can_reverse`, device state telemetry.

6. **Value range validation** — invalid inputs must throw `AlpacaException` with `error_code() == AlpacaError::InvalidValue`, not silently normalize or throw a generic error (ConformU specifically tests boundary values). The one exception is a Focuser `Move` outside `0..MaxStep`, which ConformU expects to stop at that limit, so the driver clamps and the test asserts the limit on the wire ([ASCOM contract](ascom-contract.instructions.md#ascom-exception-vocabulary-pick-the-right-one--conformu-checks-it), #2028).

7. **State machine contracts** — device state follows ASCOM rules without needing hardware (e.g. `CameraState == Idle` before any exposure, `Slewing == false` and `IsPulseGuiding == false` when connected and idle (a camera or a Remote Alpaca telescope whose `CanPulseGuide` is false: `PropertyNotImplemented`), `NotConnected` from both while disconnected). These have caught real bugs: iOptron's settle loop prematurely declared slews complete, SynScan's `IsPulseGuiding` always returned false, SVBONY's `CameraState` got stuck after SDK hangs.

8. **Unsupported method error codes** — a method the device doesn't support must throw `MethodNotImplemented` (or `PropertyNotImplemented` for a property, both 0x400), not a generic `DriverException`. `InvalidOperation` (0x40B) is for a *supported* member called in a state where it can't currently run, not for a member the hardware lacks — see the [ASCOM exception vocabulary table](ascom-contract.instructions.md#ascom-exception-vocabulary-pick-the-right-one--conformu-checks-it). ConformU distinguishes "not implemented" from "driver error." `Action()` called with a name not in `SupportedActions` throws `ActionNotImplemented` (0x40C) instead — a distinct code, not `MethodNotImplemented`.

   Cases 6-8 are the **ASCOM contract tests**: they exist specifically because a generic "does it throw?" test (case 3/4) is not enough to pass ConformU, which checks the exact Alpaca error code and state-machine behavior. See `/driver-build` Step 7 for the full pattern and worked examples per device type, and `require_alpaca_error` in `AlpacaCore/tests/driver_rig.h`. **The vendor file and its sweep entry together cover all 8 cases, 30+ assertions total** — cases 6-8 alone should add 10-15 assertions on top of the 5 basic cases; if you have significantly fewer you are probably not testing enough error codes and state transitions.

9. **Config save→load round-trip** in a `test_routing` config runner (`AlpacaHTTP/tests/test_routing_*config*.cpp`) — `configuredevice` then read back `configureddevices` and assert **every persisted field survives** (index/id, filter names, PWM/port config, etc.). The automated catch for the two silent-data-loss classes described in [Enumeration index fields](http-integration.instructions.md#enumeration-index-fields--unique-names--auto-numbering-all-vendors). Model it on the existing ToupTek AFW filter-wheel round-trip test. This is an `AlpacaHTTP`-level integration test, additional to the 8 vendor unit tests above, not a substitute for cases 6-8.

### Hardware-free driver tests via the SDK seam (ToupTek, QHY, gphoto and SVBONY camera — extend to other vendors)

Related decision: [SDK seams](../../docs/decisions/0015-sdk-seams.md) (why one seam per vendor library, the destructor shape and the Locked decorator).

The SVBONY camera has the same seam (`SVBSDK` in `svbony_sdk.h`, `FakeSVBSDK`, `LockedSVBSDK`, issue #1010).
The Player One camera and Phoenix Wheel have it too: `PlayerOneSDK` / `FakePlayerOneSDK` / `LockedPlayerOneSDK` for the camera, and `PlayerOnePWSDK` (`playerone_pw_sdk.h`) / `FakePlayerOnePWSDK` / `LockedPlayerOnePWSDK` for the wheel, whose `create_playerone_filterwheel(device, index, sdk)` overload leaves the two-argument factory on the real singleton (issue #1256).

The ToupTek drivers take the SDK through the abstract `ToupTekSDK` interface
(`touptek_sdk_wrapper.h`): production factories pass the `ToupTekSDKWrapper`
singleton; every factory has an overload taking a `ToupTekSDK&` that tests use
to inject the scripted `FakeToupTekSDK` (`tests/fake_touptek_sdk.h` — throws
from any named call, canned enumerations, ref-counted open/close counting,
scripted wheel-position sequences). This makes the highest-risk paths —
error/throw cleanup, ref-count balance, reconnect, enumeration index math —
unit-testable without hardware (`test_touptek_fake_sdk.cpp`). Rules:

- New ToupTek driver code must reach the SDK only through the injected `sdk_`
  member, never `ToupTekSDKWrapper::instance()` directly.
- A connect-path or cleanup fix in a ToupTek driver should come with a fake-SDK
  test reproducing the failure (throw from the exact call that regressed).
- When touching another vendor's wrapper significantly, adopt the same seam
  shape there (one abstract interface + factory overload + scripted fake) —
  the reusable pattern from issue #104. The gphoto camera has the same seam since
  #546 (`GPhotoSDK` / `FakeGPhotoSDK` / `LockedGPhotoSDK`, plus a `RawDecoder`
  seam for libraw). The two original seams differ in one
  detail worth copying deliberately rather than by accident: `ToupTekSDK` has
  a public virtual destructor, `QHYSDK` a protected non-virtual one. **Prefer
  the QHY form for a new seam.** Nothing owns a seam pointer in either design
  (drivers hold a reference, workers capture a raw pointer, implementations
  are statics or stack objects), and the protected non-virtual destructor is
  what stops `delete` through the interface from compiling at all. ToupTek's
  public virtual destructor predates that reasoning; it is harmless there and
  not worth churning, but it is not the shape to copy.
- **QHY has the same seam** (`QHYSDK` / `FakeQHYSDK` / `LockedQHYSDK`, issue
  #321), and for QHY it is the *only* way to test a connect at all: the first
  `libqhyccd` call spawns `PnpEventListenerThread`, which segfaults in
  `libusb_hotplug_register_callback` on any host without a working USB stack,
  so the real singleton cannot be touched on a test runner. Two extra rules
  apply there. **(a) No QHY fake method may block** — the camera driver's
  exposure body (its `util::CaptureSession`) and its slot bodies (temperature,
  telemetry, cooler-off, pulse guide) are joined with no time bound (#1736), so
  a blocking fake makes the driver's disconnect or destructor wait for it.
  **(b) Every body reaches the seam through `sdk_`**: none is detached since
  #1736, so none outlives the driver, and the seam object outlives every driver
  built on it (rule 2 in `fake_qhy_sdk.h`). The captured `QHYSDK*` that a
  detachable worker once needed went with the last detach.
  Rule (a) has one sanctioned escape hatch: `FakeQHYSDK::before_call`, a hook that
  is null in every ordinary test and that a case sets deliberately to make one
  named fake method block (the three #339 cases use it to prove the
  slowest-forward watchdog, the cancel forward's own timing and the cancel
  overtake); a case that sets it owns the consequences and must release the
  block before its driver is destroyed. The one timed block is opt-in too:
  `FakeQHYSDK::set_timing_clock()`, null in every ordinary test, makes
  `guide()` block for its pulse as `ControlQHYCCDGuide` does; the fake
  ConformU host sets it (#2693).
- **When a fake and the real SDK disagree, the fake must be the HARSHER of the
  two** (`fake_qhy_sdk.h`, issues #373/#365/#390). A fake that answers a
  plausible value where hardware answers a sentinel, or that settles instantly
  where hardware converges, produces green tests for driver code that breaks on
  the bench — and the plausible answer is the dangerous one precisely because
  nothing looks wrong. Three QHY examples, two now fixed and one re-scoped and all worth
  recognising in the next fake: `get_param()` answered `0.0` for an unsupported
  control where `GetQHYCCDParam()` answers `QHYCCD_ERROR` (~4.29e9), so
  "unsupported" and "reads zero" were indistinguishable; `get_mem_length()`
  was reported as ignoring the binning it had been told about, and acting on
  that entry literally made the fake worse, which is its own lesson: **a gap
  entry is a claim about the real SDK, and it can be wrong.** Check the
  units against the only caller before "fixing" one. It also exposed a
  second, sharper rule: **a fake's paired calls must agree with each other**,
  since `get_mem_length()` and `get_single_frame()` are used together (size a
  buffer from one, fill it with the other) and hardware cannot deliver an
  image larger than `GetQHYCCDMemLength()`. Fixing one of a pair alone turned
  a parity gap into a heap-buffer-overflow inside the fake, which reads as a
  driver bug in an ASan/TSan job. Write the units down where the state lives
  (`roi_` is in binned pixels, because that is what the driver passes) and
  pin the pairing with a case, not just the single call; and
  `control_temp()` wrote its target straight into `CURTEMP`, an instant settle
  the real `ControlQHYCCDTemp` PID can never produce, which would have let a
  driver that merely reads back its own setpoint pass a thermal test. Keep the
  `KNOWN PARITY GAPS` block at the top of a fake exhaustive, and prefer closing
  a gap to documenting it. **Give a fake's shared setup ONE home**: the
  one-camera `make_fake()` was copied verbatim into three QHY test files
  (issue #342) and is now `FakeQHYSDK::with_one_camera()` next to the canned
  camera it builds, so a change to what a default test fake looks like cannot
  be made in two files out of three.
- **Poll-until-settled loops keep the sleep cadence in the driver but put the
  DECISION in `util::ConsecutiveSettle`** (`util/poll_settle.h`, issue #105):
  stability-run + poll-budget semantics, unit-tested with scripted sequences
  (`test_poll_settle.cpp` — bounce, fast-homer, timeout, final-poll settle).
  Use it for any new loop of that shape (the AFW `wait_for_slot` is the
  reference); single-edge loops ("poll until IsSlewing flips") don't need it.
  One hand-rolled instance remains BY DESIGN: the iOptron slew-settle loop
  (`ioptron_telescope_driver.cpp`, `kRequiredStableReads`) shares the
  consecutive-run core but has a clock-deadline budget and a dual exit
  (target-reached OR stabilized) — forcing it onto the poll-budget API would
  fake a parameter. Unify if a third instance of that extended shape appears.

### Test-seam fields: one struct of hooks per driver (#3887)

A driver's callback hooks and spawn seams are fields of one plain struct in its public header
(`OnStepTelescopeSeams`, `QhyCameraSeams`), typed `util::TestHook<R(Args...)>` or `util::TestSpawn`
(`util/test_seams.h`), and a test reaches them through the driver's one access function:
`seams_for_testing(driver).<field>.set(fn)`; an empty function clears a hook.

- A driver's new callback hook or spawn seam is a field of that struct, never a new
  `set_*_hook_for_testing()` or `set_*_spawn_for_testing()` free function. The field's comment says where the hook
  runs and which driver locks are held there.
- The driver binds each `TestSpawn` in its constructor; `set()` on an unbound one throws. The access function throws
  on another vendor's driver, and a test checks that for every driver with seams.
- A hook point in a destructor calls `run_noexcept()`.
- Poll control, state queries and test actions (`poll_status_now_for_testing()`) keep their free functions.
- The struct is a member (composition, [decision 0013](../../docs/decisions/0013-designs-to-avoid.md)): no base
  class, no `#ifdef`, and nothing on `AlpacaDriver` or a device interface.

### Vendor wrappers over a fake C library

The seam fakes above replace a wrapper whole, so the wrapper itself (its SDK error-code mapping, struct conversion, slot lookups and open bookkeeping) never runs in a test. A fake of the C library below it runs it. Choose the test executable according to the API the wrapper calls:

- **A shared system C library that only one vendor's code calls** (libgpiod for the ASIAIR switches, hidapi for Astroasis): stub its functions inside `alpacacore_tests`, in one file that is the only one defining those symbols (`zwo_asiair_stubs.cpp`; `astroasis_hidapi_stubs.cpp` in #2879). Nothing else in the binary calls the library, so nothing loses the real one.
- **Linux system calls shared with other code** (iGuider V4L2): compile the wrapper source into a separate Catch2 executable, `alpacacore_iguider_v4l2_tests`. Link it with `LINKER:--wrap` for open, ioctl, close, mmap, munmap and poll, and register it with `catch_discover_tests`. Reserve a descriptor range for the fake camera. Forward unrelated opens, closes, mappings and polls to the real functions. The iGuider fake handles camera ioctls only and returns EBADF for other descriptors.
- **A libc function that a shared library calls** (`getaddrinfo` below libcurl): a separate executable that defines the function, exports it (`ENABLE_EXPORTS`) and reaches the real one through `dlsym(RTLD_NEXT, ...)`: `alpacacore_http_client_lookup_tests`.
- **A static vendor SDK `.a`** (ZWO, then QHY, SVBONY, Player One, libgphoto2 and the ToupTek family): the wrapper sources compile again into their own test executable and link against the fake in place of the `.a`, which cannot share a binary with the real static libraries `alpacacore_tests` links. ZWO is the first (#2878): `fake_zwo_c_api.cpp` and `fake_zwo_c_api.h`, cases in `test_zwo_c_api_wrappers.cpp`, executable `alpacacore_zwo_c_api_tests`. The rest of this section is this shape; the fake rules also apply to the other shapes.

A wrapper that already has a compile-time seam below it (the ToupTek family's `Api` traits, `test_toupcam_family_sdk.cpp`) keeps it.

- **The fake.** One `.cpp` defines every C function the wrappers call, including the vendor headers so a signature drift is a compile error; it is the only file in its executable that may define them. A header is the cases' control surface: one state struct per library holding each unit in the SDK's own structs (slot order, plus the values the calls read and write and a `listed` flag for a pulled unit), `reset()`, and two tools every follower keeps. `script(fn, {codes})` makes the next calls of that function return those codes without doing the work (`kPass` answers normally), so a case fails the exact call it means. The call ledger records each call and the id it named, so a case asserts what the wrapper sent (a close after a failed init, no call after a retired link). The fake answers the SDK's error codes on the harsher side ([decision 0015](../../docs/decisions/0015-sdk-seams.md) rule 4): an unknown id, a unit not open, a pulled unit as the rig saw it. It keeps a `KNOWN PARITY GAPS` block, never blocks (rule 5), and is single-threaded: the cases call the wrapper from the test thread.
- **Singletons.** A wrapper is a process-wide singleton, so its open table outlives a case: every case closes each link it opens (an RAII holder), and `reset()` throws when a unit is still open.
- **Build.** The vendor's `CMakeLists.txt` publishes two properties on its target: `ALPACACORE_SDK_WRAPPER_SOURCES` (absolute paths of the sources that include an SDK header, plus any SDK-free source they need) and `ALPACACORE_SDK_INCLUDE_DIRS`. `AlpacaCore/tests/CMakeLists.txt` adds the executable with one call, `alpacacore_add_fake_c_api_tests(alpacacore_<vendor> <fake.cpp> <test.cpp>)` inside `if(TARGET alpacacore_<vendor>)`; the function links `alpacacore` and Catch2's main only, never a vendor library, so the fake's symbols never meet the real ones, and registers the cases with `catch_discover_tests`. ctest then runs them in every job that runs the suite (the coverage shards and ASan+UBSan included), and gcovr merges the wrapper lines of both executables by source path. Nothing is added to `TEST_SOURCES`, and `alpacacore_tests` is unchanged.
- **What it finds.** Run the cases under ASan+UBSan before calling a wrapper clean. #2878 found C-string copies of fixed SDK char arrays (now `util::sdk_text()`) and loads of SDK enum values the C++ enum does not name (now `util::sdk_raw()`, `alpacacore/util/sdk_text.h`); both helpers are vendor-neutral. A wrapper line that only an exception can run (gcov `=====`, an NRVO local's cleanup on a closing brace or a lambda's header) is reshaped, not excluded: the converter takes its result by value, the lambda becomes a named function (#2878, #2894).

### pty-backed fakes: never write to the master with a blocking write

A fake that answers a driver over a pseudo-terminal must open its master
non-blocking and write through `pty_write_bounded()` from
`AlpacaCore/tests/fake_pty_write.h`, passing its own `stop_` flag. Open the
pair through `PtyPair` in that same header rather than a hand-rolled
`posix_openpt()` block: the hand-rolled shape leaked the master on every
setup-failure path and ignored a failed keep-alive open, and it had been
copied six times before #387 replaced every copy; all six fakes now hold a
`PtyPair`, and `test_fake_pty_write.cpp` pins its ownership contract. A bare
`write(master_fd_, ...)` on a blocking master parks the fake's worker thread as
soon as the driver stops draining — which is normal as a concurrency test winds
down — and the destructor's `join()` then never returns, because the thread is
asleep in `write()` and never reaches the `stop_` check. The result is a hung
process, not a failing test, and it is a race, so it shows up as an occasional
CI hang rather than a reproducible red (#424, the shape #364 describes).

Dropping a reply is the correct answer here: a reply the driver is not draining
is one it was never going to read, and a fake whose destructor can hang is worse
than one that drops a frame.

### A fake mount on FakeMountServer gets one command per call

`FakeMountServer` gives its responder the bytes of one `recv()`. On a busy host that is a command with no reply (a stop, a jog, a guide pulse, a rate) and the read after it, for example `:Qn#:Q#:Te#`: a responder that looks at the whole chunk then gives the read no reply, or a wrong one. For a protocol whose commands end with `#`, wrap the responder in `FakeMountServer::hash_terminated()`, or split the chunk in the fake as `FakeZwoMount` does, and return an empty string for each command with no reply.

### Filter wheel move model: one case set over ZWO EFW and QHY CFW3 (#1629)

`AlpacaCore/tests/test_filterwheel_move_model.cpp` runs six case bodies unchanged over the ZWO EFW driver and the QHY CFW3 driver: `Position` is -1 while moving then the target, a valid write returns without waiting, an out-of-range write is `InvalidValue`, `InvalidValue` precedes `NotConnected`, a cache primed at connect needs no device read, and transit slots (including the pre-move slot) never reach `Position` (failure 0001). The bodies are templates over a rig struct; a rig only builds the driver, scripts a slow move and counts device reads. Both drivers pass all six (the ZWO EFW since #3920: a cache seeded at connect and a kept move target).

- No shared filter wheel move-model module is extracted while a case diverges on a driver it would serve.
- A `[!shouldfail]` case anywhere says next to it why it must fail; one that waits for hardware also names the reading that settles it.
- A wheel driver that joins the test adds a rig and the `TEST_CASE` pair; it does not edit or copy a case body.
- The ZWO upper slot bound (`set_position`) is not proven by the out-of-range case: the SDK fake also refuses the slot. The QHY transit rig only calls `slow_moves()`, so its transit case is the same evidence as the moving case.

### Mount motion scenarios: one case set over every mount (#3555)

`AlpacaCore/tests/mount_scenarios.h` holds fixed motion scenarios, each one a past mount bug: a PulseGuide during a GOTO, a Park that ends a MoveAxis, the stop a Connect owes after a lost link, AbortSlew and Tracking, AbortSlew while parked or during a Park, a GOTO that a MoveAxis interrupted, a Disconnect, removal or shutdown during a MoveAxis and during a GOTO, a Disconnect right after a Park or a slew over a MoveAxis, also with a silent mount, a Disconnect after an AbortSlew that failed (also of a GOTO from an earlier session) or a MoveAxis stop that the mount ignored, and the verified stop, the AbortSlew of a mount at rest or the new motion after which the next Connect sends no stop, Slewing after AbortSlew until the stop is confirmed, a Park that stops short, a Park during Unpark, the settle time after a landing, what ends it and a PulseGuide in it, which is refused, a PulseGuide with Tracking off, the AxisRates list against MoveAxis, a blocking slew across a Disconnect and Connect, two configured entries for one mount brand (`one_mount_per_bridge` says that the second Connect is refused). Every mount with a seeded sequence test (ZWO AM, OnStep, iOptron, Bisque, SynScan, Celestron NexStar, Sky-Watcher, Rainbow Astro) runs all of them from its `*_mount_sequences.cpp`, in a `<Mount> - shared motion scenarios` case tagged `[mount-scenarios]` (iOptron splits them over two cases with `ScenarioTable::part` and `parts`, because one case comes near the 900 s limit under the nightly sanitizers), on the same `MountSequence` it uses for the seeds. A scenario is a replay of sequence steps (the `MOUNT_SEQUENCE_STEPS` text), with checks of its own where the step checks do not reach.

- **When a mount ordering or timing bug is fixed, its regression case is added as a scenario**, citing the issue, in the same PR, so every mount runs it, not only the one that had the bug. The driver's own case stays in its vendor file.
- A mount that cannot run a scenario lists it in the skip list of its case with the reason, and the case prints it as a warning; a scenario never passes on a mount by doing nothing. A scenario that fails on a mount names the open issue in its skip reason, and the fix removes the skip.
- A driver whose poll waits on the task clock for its turn at the link calls `clock.set_track_notified_waits(true)` in its `make_mount()` (Rainbow Astro): the stepping loop then waits for a poll that a client command woke, and does not run its mount-time budget out first.
- The fake's sky runs on the task clock from a fixed date, and a clock write of the driver does not turn it. `SteppedSequence` therefore holds a `HostClockTrustGuard{false}`: each mount keeps its own clock, and a seed gives the same result at every time of day (#4034).
- A step a scenario needs and `MountSequence` lacks is added there as a virtual for every mount, never built in a second fake layer.

### Test CMake Integration

When adding a test file for a new vendor device:
- Add `test_<vendor>_<device>.cpp` to the conditional `TEST_SOURCES` list in `AlpacaCore/tests/CMakeLists.txt`, guarded by `if(TARGET alpacacore_<vendor>)`.
- Add `target_link_libraries(alpacacore_tests PRIVATE alpacacore_<vendor>)` in the matching conditional block.
- Build and run all tests (`cmake -B build-vendors -DALPACACORE_ENABLE_<VENDOR>=ON && cmake --build build-vendors --target alpacacore_tests && ./build-vendors/tests/alpacacore_tests`, from `AlpacaCore/`) before considering the driver complete. Use `build-vendors`, not `build`: CMake caches `CMAKE_CXX_FLAGS` and the vendor options from the first configure of a directory, and a `build` under AlpacaCore/ may hold an earlier one (from #588 until #1251 a default pre-flight left a sanitized, vendors-OFF configure there; a full pre-flight, `PREFLIGHT_FULL=1`, now builds in the `build` directory under AlpacaHTTP/ and deletes the AlpacaCore one, and the default quick run builds nothing), so reusing it can compile no driver and stay sanitized whatever you pass.

### ConformU version (arm64 timing bug)

**ConformU 4.5.0 has a known arm64 timing bug — use 4.5.1+; the standard is 4.6.0-rc.1 (build 56430, a GitHub pre-release, pinned on a board instruction and checked on one camera (ZWO ASI6200MM Pro, 2026-11-01) and one telescope (iOptron HAE29C EQ, 2026-11-04), both recorded in `SUPPORTED-DRIVERS.md`).** On arm64, the *first* Camera-device member returning each distinct .NET response type (`CameraState`/enum, `CameraXSize`/int, `SensorType`/enum) in a fresh ConformU process is charged ~0.13-0.22 s "OUTSIDE FAST RESPONSE TIME TARGET", while AlpacaBridge answers in <1 ms (confirmed via TRACE-level dispatch timing AND a loopback packet capture during SC715C validation, 2026-09-11: the request/response round trip was 3 ms; the ~140 ms was entirely client-side, between ConformU receiving the response and issuing its next request). Root cause: the official `conformu.linux-arm64.tar.xz` 4.5.0 release was accidentally published without `PublishReadyToRun`, so .NET JIT-compiles each new generic-over-value-type instantiation (`TimeFunc<CameraState>`, `TimeFunc<int>`, `TimeFunc<SensorType>`) on first use — reproducible on ANY vendor's camera driver on this rig (confirmed identically on ZWO ASI120MM Mini), not a driver bug. Filed and fixed upstream: [ConformU#31](https://github.com/ASCOMInitiative/ConformU/issues/31); the maintainer's 4.5.1 beta (rebuilt with `PublishReadyToRun`) was clean, and so are 4.5.2-rc.1 and 4.5.2; 4.5.3 is the same ReadyToRun (`PublishReadyToRun`) publish build with only the ConformU#36 fix added, and was pinned provisionally until a camera and a telescope run with it were recorded in `SUPPORTED-DRIVERS.md` (both recorded 2026-10-25: the ToupTek ATR2600M and GPCMOS01200KPF, and the TeSeek HM-17). 4.5.1 can no longer be downloaded (the beta URL now serves rc.1), and reports made with it stay valid, as do reports made with 4.5.3 (build 56334) and 4.5.2 (build 56139). Install the standard from the sha256-checked v4.6.0-rc.1 release asset, as `/conformu` step 2g does — do NOT validate a driver's timing against a 4.5.0 arm64 run; a "3 members took longer than their target response times" result showing exactly these three members (and nothing else) is this bug, not a regression to chase in driver code. The same class of bug hit Telescope devices too (`AlignmentMode`, `EquatorialSystem`, `SideOfPier` — first use of each enum type).
