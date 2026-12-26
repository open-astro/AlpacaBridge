---
applyTo: "AlpacaCore/src/**,AlpacaCore/include/**,AlpacaCore/tests/**"
---

## Driver concurrency and lifecycle

Shared rules for every vendor, moved verbatim from `AGENTS.md`, which keeps the
core rules and routes here. A rule that applies to a second vendor belongs in
the matching shared file, not in a vendor file.

### Driver concurrency & lifecycle (read before writing a driver)

**ConformU rate-offset tests and the position model (PR #221, 2026-08-25).** ConformU measures
`RightAscensionRate`/`DeclinationRate` by sampling RA/Dec BEFORE the rate write and 10 s after it,
with a 5% tolerance — at the 0.05 arcsec/s low rate that is 0.025 arcsec over 10 s. Any position
discontinuity inside the rate setter fails it: a hardware re-anchor (`refresh_position_cache_locked(true)`)
on a MOVING axis shifts the reported position by up to one encoder count (~0.31 arcsec on the Wave
100i) plus start latency, which read as a 27% RA "rate" error, while the stationary Dec axis passed.
Rate setters must re-anchor the dead-reckoning model in place (`anchor_model_locked()`), never on
hardware. Also: ConformU runs ON the SBC over localhost — the dev VM's LAN path has 2-90 ms spikes
that stamp constant `Can*` getters with 0.10x s FAST marks — and a Bash tool timeout kills a child
ConformU mid-slew, so launch it detached (`setsid nohup`) and poll a done marker. Motor-controller
mounts store no site: set SiteLatitude/Longitude in the device config first, or every pointing
member throws `InvalidOperation` (decision 0019, #1474) and ConformU's CheckMethods fail.

**Apply this checklist up front.** ConformU is single-threaded and catches *none*
of the races below — code review plus the TSan concurrency stress suite do
(`[stress]` tests under the `sanitizers-tsan` CI job / `RUN_TSAN=1` pre-flight,
issue #101); a miss that neither catches becomes a review round. The rules are
vendor-agnostic; do them in the driver from the start.

**Threads & shutdown**
- Async connect: inherit the shared base —
  `class FooDriver : public XDriver, protected alpacacore::AsyncConnectable`
  (`<alpacacore/async_connectable.h>`, issue #100). It owns the connection
  thread, the `shutting_down_` destructor guard, and the never-drop-a-racing-
  disconnect protocol (pending-disconnect record/consume + Idle-published-
  under-the-lock tail). **Do not hand-roll `start_connection_task` /
  `connection_thread_` / `connecting_` in a driver.** The driver obligations
  (each one line, all contractual — see the header comment): destructor calls
  `shutdown_connection()` FIRST; `connect()`/`disconnect()` forward to
  `start_connection_task(true/false)` and `get_connecting()` returns
  `connection_task_active()`, all three written as `ALPACA_ASYNC_CONNECT_FORWARDERS()`
  in a public section, never by hand (issue #1757; `scripts/check_connect_error_hook.py`
  fails a driver without it); `set_connected` gates with
  `record_disconnect_if_connect_in_flight(...)` / `consume_pending_disconnect()`
  after taking the driver mutex, before the idempotency early-return. A Connect that
  `consume_pending_disconnect()` answers with true returns at once, in every driver: the
  connect task's tail then runs `set_connected(false)`, which drops the loss reason and closes
  what a lost link left open (issue #4020). Do not tear down there. A driver whose link can be
  lost passes its link-aware value to `consume_pending_disconnect()`, or drops the lost session
  before that call: with the raw flag the Connect tries the lost device first. The lost link cases
  of `test_contract_sweep.cpp` run every fake-backed host. A driver
  with an extra sync-connect window the base can't see (e.g. the AFW's
  mutex-released homing poll) records it itself via
  `record_pending_disconnect()`. **A driver whose `set_connected(true)` is itself slow
  (a serial handshake, an HTTP fetch, a GPIO request) must also hold a driver-level
  `transition_mutex_` across the whole of `set_connected()`** (issue #528): the base gates
  only see an *async* connect, so a sync disconnect landing inside a sync connect saw
  "not connected" twice and returned as a no-op while the connect stored true. Never
  take `transition_mutex_` in a getter. A command may also take it when its wire exchange
  and state update must stay in one connection, as for Bisque MoveAxis and Celestron
  NexStar's site and time writes. Such a command can wait several seconds for a connect
  handshake or disconnect. Where the wrapper owns the I/O lock, the order is
  `transition_mutex_` → `initiator_mutex_` → wrapper I/O lock → `mutex_` (decision 0016).
  **A pending network connect can be cancelled** (#2712): `connect_cancel()` is one atomic flag,
  cleared when a connect task starts, set when a Disconnect is recorded against it (async or
  sync gate), cleared when the task ends. A mount driver passes it to its wrapper's connect,
  which passes it to `util::connect_tcp()`; the host name lookup and the TCP connect stop within
  50 ms, and the driver throws `connect_cancel_message("<device>")` ("<device> connection
  cancelled by Disconnect"). It reaches the lookup and the connect only: handshake reads keep
  their own timeouts. A flag, not a callback or a virtual (decision 0013 rule 5); a driver that
  does not read it is unaffected. All eight mount drivers that connect through it (Bisque, Celestron NexStar and
  CGX, iOptron, OnStep, Rainbow Astro, SynScan, ZWO) and the OnStep focuser, rotator and switch pass it.
- **Operation task threads: use the slot where a driver has adopted it.** The Celestron
  (NexStar and CGX), SynScan, Sky-Watcher and iOptron telescope drivers, the Bisque telescope's pulse guide, the OnStep
  telescope's MoveAxis re-send (#1378), Park/FindHome tail (#1430), status poll (#1783; its slot is `util::PolledState`'s since #2495) and pulse-end tick (`pulse_measurement_`, a one-shot measurement slot that publishes through the module), the ZWO telescope's GOTO setup, pulse drain, disconnect teardown, telemetry poll (#1918) and host clock re-sync (#2419), the OnStep, Celestron NexStar and SynScan host clock re-syncs (#2419), the Rainbow Astro telescope's motion, pulse-end, stop-verify and host clock re-sync bodies, the ZWO camera's pulse-guide turn-off (#1667), the QHY camera's temperature, telemetry, cooler-off and pulse-guide bodies (#1736) and its uncooled USB check (#3897), the SVBONY camera's pulse drain (#2735), and the Gemini focuser and flat panel run their operation bodies (async slew,
  park, home, pulse-guide timer, slew-completion tail, move re-send) in a `util::AsyncOperation` slot
  (`AlpacaCore/include/alpacacore/util/async_operation.h`, [decision 0006](../../docs/decisions/0006-async-operation-ownership.md)).
  The slot owns thread start, reaping of replaced bodies, cancelled-vs-superseded stop
  reasons, cancellable `ctx.wait_for()` polling, the kept failure and the join at
  destruction; it never detaches a thread. **A new driver must not hand-roll a task
  thread (no own `std::thread` member, no `reap_*`/`task_wait_for` helper): use the slot.**
  `wait_for_return()` waits for the current body to return without cancelling it (#3621).
  Exclude concurrent `start()` and `cancel_all_and_join()` calls while waiting.
  Hold no lock the body still needs.
  Call `start()` and `cancel_all_and_join()` without the driver `mutex_` held, join the
  slots in the destructor before members are destroyed, and never call `start()` or
  `cancel_all_and_join()` from a body of the same slot (the paragraph after rule 10 in the
  header comment). A body that calls anything throwing still catches it to reset the
  driver's own state (`slewing_cached_`, `parking_`) before the slot keeps the failure;
  an uncaught throw would leave those flags set. Bounding a body stuck in a no-timeout SDK
  call stays the caller's job (see the handle-reference-counting item below).
- **Threads that are not in a slot keep these rules.** Hand-rolled threads remain in
  the exposure workers of cameras not yet on `util::CaptureSession` (Player One, ZWO, SVBONY, ToupTek, QHY and gphoto
  are; decision 0020) and the GPIO soft-PWM workers; the list is a sample, not a roster.
  - **Never `.detach()` a thread that touches `this`.** A `sleep_for` timer that later
    writes a member is the classic trap: if the object dies mid-sleep the wakeup writes
    freed memory (UB). Make it a joinable member thread with a cancel flag +
    `std::condition_variable`, and cancel + join it in the destructor. No driver detaches a
    thread any more (the QHY camera's exposure worker was the last, removed by #1736); add
    no new one. The 2026-07
    full-codebase audit found this rule held on every connect/disconnect *lifecycle*
    path but violated on a dozen *operational* paths; apply it to every thread a driver
    spawns, not just the connection machinery.
  - An async tail that calls anything throwing (e.g. a `*_locked()` helper that rethrows
    `NotConnected`) must be wrapped in try/catch inside the lambda or it
    `std::terminate`s the whole server.
  - A `joinable()` pre-check before spawning a shared member thread is a double-start
    race unless the check, spawn and assign run under one mutex.
  - The destructor joins **every** background thread that is not in a slot (connection,
    exposure, timers) before members are destroyed.
- **Serialize reapers across the whole join.** `AsyncOperation::cancel_all_and_join()`
  takes its body out of the slot before joining; a second caller can see an empty
  slot while the first still owns a running worker. (A `start()` during that join is
  refused with `InvalidOperation`, #1713; a second reaper is not.) A driver-level lifecycle/handoff
  lock must cover that entire join and prevent teardown from closing its handle.
  Background bodies must not acquire the lock their joiner holds. Concrete failure:
  [CGX handoff/disconnect race](../../docs/failures/0011-cgx-handoff-disconnect-race.md).

**Handles, locks & disconnect — the #1 source of use-after-close bugs**
- **Getters never wait on device I/O** ([decision 0016](../../docs/decisions/0016-getters-never-wait-on-device-io.md)).
  The driver `mutex_` is a short state lock and is never held across an SDK call, a
  serial exchange, a connect handshake or a move; the one exception is a camera's
  short `with_camera`/`with_handle` SDK calls (the camera exception below). Device transactions run under one
  per-link I/O lock (an `io_mutex_`, or the lock of the `TtlStatusCache` or
  protocol wrapper that already serialises the wire). The `StateSnapshot` mutex is not
  an I/O lock ([decision 0010](../../docs/decisions/0010-snapshot-served-state.md)):
  a getter served from a snapshot already meets this rule.
  Identity, limits and capabilities (`Name`, `Max*`, `Can*`, names
  lists) are published at the end of connect (the `UniqueID` is the router's stored ID, decision 0018); `Connected` is lock-free. Lock order in
  a converted driver: `transition_mutex_` → I/O lock → state `mutex_` (leaf of the driver's own locks) →
  SDK-wrapper mutex; the base `TelescopeDriver` per-axis GuideRate setters take `guide_rate_axis_mutex_` before
  all of these, and nothing else takes it (#2465). A camera's operations keep `mutex_` →
  operation lock (`readout_mutex_`, …) → SDK-wrapper mutex, and a driver not yet converted is a
  `partial` row in the decision 0016 Adoption table; the `AsyncOperation`
  slot mutex, the `StateSnapshot` mutex, the `util::PolledState` mutexes (a driver
  that composes `PolledState` for its poll-fed frame), the `util::CaptureSession` mutex (a
  camera that composes the session; it never nests with the slot mutex), the
  `util::LinkLostStamp` mutex, the `util::LostLinkLatch` mutex (#3308), the `util::TestHook` mutex (one per
  hook, held only to swap or copy the function, #3887) and the telescope's `util::MoveAxisLeaseBook` mutex (a MoveAxis cap's
  `note_axis_stopped()`, #2856) are leaves that nest under `mutex_` (decisions 0006, 0009, 0010,
  0016, 0020). `util::MoveAxisCap` (#3304) adds no leaf: its `latest()` is one atomic load, and `arm()` and
  `cancel()` are an atomic serial bump plus the slot mutex, so they run under `mutex_`; its per-axis start lock is taken first, with no driver
  lock held, and is held across a refused start's emergency stop. A leaf takes no other lock and runs
  no I/O or joins; a vendor-local leaf is named in its vendor file. Never acquire in
  reverse, and convert a whole driver class in one PR so the old and new order never mix
  in one class.
- In a converted driver, a `*_locked` helper that reaches the wire can release `mutex_`
  partway through: the wire call drops the state lock around the exchange and takes it
  back after (OnStep's and Sky-Watcher's `Wire::call`). State read before the exchange
  may be stale after it, because another thread can change it in the gap. Re-read it
  after the exchange, or compare a counter that every change bumps. OnStep's MoveAxis
  re-send tick re-checks its stop reason and each axis's re-send flag under `mutex_`
  after its reads, before the re-send (#1728, #1729;
  [decision 0016](../../docs/decisions/0016-getters-never-wait-on-device-io.md) item 8).
- A driver that tracks the locks it holds per thread throws `DriverException` before it
  takes any lock when it cannot record one. It never takes `mutex_` untracked: the wire
  call then cannot drop it, and every exchange runs under the state lock, which
  [decision 0016](../../docs/decisions/0016-getters-never-wait-on-device-io.md) items 1
  and 8 and Rule 6 rule out. The tracker is `util::LockGate`
  (`AlpacaCore/include/alpacacore/util/lock_gate.h`), shared by the OnStep, Sky-Watcher and iOptron
  telescopes: its `StateLock::lock()` refuses on a full table (#1729, #1730; its single
  read for a getter went with #1783, since no getter reads the device any more). A newly
  converted driver composes it rather than copying it.
- An SDK call on a closable handle is safe only if the handle can't be closed
  underneath it. In a converted driver, `set_connected(false)` clears state under
  `mutex_` and releases it, then takes the I/O lock across the close, so the I/O
  lock is never taken under `mutex_`. A camera's disconnect follows the same sequence,
  with its operation lock (`readout_mutex_`, `image_operation_mutex_`, …) in the place of
  the I/O lock: it clears state under `mutex_`, releases it, then takes the operation lock
  across the close (decision 0016 items 4 and 6). A driver that still takes the op-lock (`readout_mutex_`,
  …) nested under `mutex_` across the close is a `partial` row in the decision 0016
  Adoption table, with its issue. In both, the operation also re-checks `ensure_connected()`/`!handle_` under
  that lock before the SDK call. A snapshot-then-call gap with no re-check is a
  use-after-close.
- **A "copy the handle out, then call the SDK" helper is a trap** — returning the
  handle from a locked getter and calling the SDK *after* the lock releases is
  exactly the snapshot-then-call gap. Use a `with_handle([&](auto h){ return
  sdk.foo(h); })`-style helper that holds the I/O lock across the SDK call.
  Reviewers will flag these one method at a time; convert the whole class at once.
  **Camera exception:** the ToupTek and gphoto camera drivers (`with_handle`) and the ZWO,
  Player One and SVBONY cameras (`with_camera`, issue #116) hold `mutex_` across
  short SDK calls during operations. A camera's connect and disconnect are not
  operations and run under the transition lock with `mutex_` released, like any driver. A
  camera moves its operational calls to the rule above only after a measurement shows a getter stall. The exposure body (a
  `CaptureSession` body, or a worker not yet converted) keeps
  a bare snapshot — it must not hold any lock across a blocking image wait
  (`SVBGetVideoData`, `POAGetImageData`), and its close is
  stop-and-joined first. Same exemption for a call that blocks for its whole
  duration on the device (SVBONY `SVBPulseGuide`). A helper returning a
  **reference** into a locked container (`control_caps_`) is the same trap one
  level up — return by value.
- `set_connected(false)` clears driver state (`connected_`, handle, cached info,
  element/name containers) **before** the SDK close, so a throwing close can't trap
  the driver half-connected. A getter that checks `connected_` and then re-locks to
  index a container disconnect clears has a TOCTOU — re-assert the connection under
  the lock before indexing.
- **Connect side (mirror of the above):** once you've opened the handle, guard the
  **entire** remaining init so any throw closes it before returning. If `connected_`
  is only set true at the very end, the destructor's `if (connected_)` close won't
  fire — and with a **ref-counted** open (`open_count` stays at 1) the leak is
  permanent: the next reconnect bumps the count to 2, hands back the same stale
  handle, and `Close` never balances. Don't leave post-open SDK calls
  (`put_trigger_mode`, `get_serial_number`, …) outside the cleanup try.
- **A blocking SDK call with no timeout of its own can hang disconnect forever
  — bound the wait, never the join, and reference-count the handle** (QHY
  ConformU session, 2026-07; issue #1736). Some vendor SDK calls (QHY `ControlQHYCCDTemp`,
  a PID loop documented at ~10s but occasionally much longer; `SetQHYCCDParam`
  on some control IDs) have no cancellation and no SDK-side timeout. If a
  background worker (temp-control thread, cooler-off task) is stuck inside one
  when disconnect wants to join it, an unbounded `join()` hangs disconnect —
  and ConformU gives the bare `Disconnect()` method a ~5s budget (a ConformU
  timeout, not an ASCOM requirement; other clients set their own), so "just
  wait longer" is not an option. Fix
  shape (QHY camera): (1) run the body in a `util::AsyncOperation` slot;
  disconnect `cancel()`s it and waits at most 2 s on the task clock for
  `running()` to clear (comfortably under ConformU's ~5s budget), then goes on
  with the body still cancelled, never joined or detached; (2) the body checks
  its stop reason under the state lock before touching driver state, so a late
  return changes nothing; (3) the destructor's `cancel_all_and_join()` waits for
  it with no bound, the accepted cost of an SDK that never returns; (4)
  reference-count the SDK handle (`shared_ptr<qhyccd_handle>` with a
  `CloseQHYCCD`-on-last-reference deleter in the wrapper) so the disconnect's
  `close_camera()` defers the physical close until every in-flight call
  finishes. Same shape applies to any vendor SDK with a long, uncancellable,
  no-timeout call. The QHY exposure body is the exception (#1736): it runs in a
  `util::CaptureSession`, and a disconnect calls `cancel_exposure()` first, then
  `disconnect_and_join()`, which joins with no bound. When the cancel does not
  interrupt `GetQHYCCDSingleFrame`, the disconnect waits for that one call, as
  ZWO's waits for `ASIGetDataAfterExp` (decision 0020, the QHY row).

**Long-op / exposure state machines (cameras)**
- A runtime register write during a live exposure corrupts the frame. Guard it with
  an exposure-in-progress state, checked **under the same lock that publishes it**.
  A `util::CaptureSession` adopter reserves the start with `session_.reserve()`
  under `mutex_` while it snapshots its settings, then calls `session_.start(reservation, ...)` without the
  lock; the setters call `session_.ensure_settings_unlocked()` under `mutex_` (reserved, Exposing, Download,
  or a failed body still returning), and an AbortExposure that finds only a reservation calls
  `session_.record_abort()`, which `start()` applies as it publishes the exposure, so no body runs and no SDK
  exposure starts
  ([decision 0020](../../docs/decisions/0020-capture-session.md) rule 9, issue #2260): ZWO, SVBONY,
  Player One, ToupTek and gphoto do (the cooler setters stay writable on ZWO, #3840); Player One adds its own SDK term, and
  gphoto also refuses a StartExposure while a stopped body is still inside libgphoto2 after its 40 s wait
  (#1982, #3331). Checking the
  state *before* taking that lock is a TOCTOU.
- Abort/stop must **wake a blocking SDK wait** (call the SDK's stop/cancel) before
  joining the worker — setting a flag alone makes `join()` block for the whole
  remaining operation (a 10-min frame → a 10-min abort).
- Don't clear pending/dirty flags before validation that can throw; clear them at
  the *end* of the locked snapshot block, after the throwing validation.

**ASCOM contract precedence (ConformU enforces this)**
- Parameter/range validation (`InvalidValue`) precedes the connection check — an
  out-of-range id/index is `InvalidValue` even while disconnected. Every property
  otherwise throws `NotConnected` when disconnected (no early-return that skips it). The two
  exceptions are a SafetyMonitor's `IsSafe` on a lost link, which returns `false`
  ([decision 0009](../../docs/decisions/0009-link-loss-and-relink-policy.md) rule 3, #1753), and an
  ObservingConditions `SensorDescription`, which answers while disconnected
  ([ASCOM contract](ascom-contract.instructions.md#ascom-exception-vocabulary-pick-the-right-one--conformu-checks-it), #3922).

**Config round-trip (silent data loss on save)**
- Every persisted field declared per device type in the vendor's catalog schema
  (`<vendor>_fields.h`; `sanitize_device_config` drops undeclared keys), every
  non-ZWO form field `name` vendor-prefixed — the full rules live in ONE place:
  [Enumeration index fields](http-integration.instructions.md#enumeration-index-fields--unique-names--auto-numbering-all-vendors).
  The round-trip test (Required Test Case #9) is the automated catch.

> The connection-thread lifecycle lives in ONE place: `AsyncConnectable`
> (`AlpacaCore/include/alpacacore/async_connectable.h`). Every vendor driver
> inherits it (issue #100); a new driver that copy-pastes its own
> `connection_thread_` machinery is a review-blocking regression.

> A driver that refuses a connect should say why in the exception it throws:
> since #358 `AsyncConnectable` keeps that text and the router reports it to
> the client instead of a bare "Connection failed", so the message is read by
> an operator in NINA, not only in the log. Write it for someone standing at
> the mount — name the setting to change, not the internal state that was
> wrong — and **never interpolate a credential or token into it**, because it
> is now a client-facing string on an unauthenticated LAN surface, not a log
> line. It also reaches the web UI as `LastConnectError` on
> `/management/v1/configureddevices`, which is the only place the Platform 7
> `PUT /connect` path can surface a reason at all.
>
> Every driver that mixes in `AsyncConnectable` must carry
> `ALPACA_EXPOSE_CONNECT_ERROR()` in a public section: it forwards the new
> `AlpacaDriver::get_last_connect_error()` virtual to the mixin's stored
> string. The router cannot reach the mixin by `dynamic_cast`, because the
> base is inherited `protected` everywhere and a cross-cast only traverses
> **public** base paths — such a cast compiles, always returns `nullptr`, and
> silently drops every reason. A driver that omits the macro compiles and
> tests green while reporting nothing, so `scripts/check_connect_error_hook.py`
> gates it in CI and in `ci_preflight.sh`.

Two of our worst deadlocks are documented later, not in the checklist above — read
[`disconnect_locked()`](#reconnect-must-not-self-deadlock-disconnect_locked) and the
narrow-`firmware_mutex_` rule (under "Device firmware / SDK version") before touching
any connect/disconnect path or a getter that takes the coarse driver `mutex_`.

### When fixing a review finding (avoid the regression treadmill)

Related failure: [PR #99 sibling-fix misses](../../docs/failures/0003-review-sibling-fixes.md).

Across our driver PRs, most review rounds were spent on **regressions introduced by
the previous round's fix**, not new bugs. Before pushing any fix:

- **Sweep the symmetry.** A fix almost always has mirror sites that need the same
  change in the same commit: getter ↔ setter, `open` ↔ `close`, `connect` ↔
  `disconnect`, and every sibling accessor that shares the
  invariant. Nearly every regression we shipped was "fixed one of N."
- **MANDATORY before pushing any fix — write out the sibling set.** The bullet above
  is not advisory; a review round spent re-flagging the mirror of the fix you just
  pushed is a *process failure*, not a new bug. Before every push, state explicitly
  (in the commit body or PR comment) the full set of sites that share this defect's
  shape and confirm each is fixed **in this same commit** or is genuinely N/A. Do not
  push a fix for one member of a pair/family and "wait to see" if the reviewer flags
  the rest — grep for them yourself first. Concrete misses this cost us on the ToupTek
  AFW PR (#99), each an avoidable extra round:
  - Fixed `set_readout_mode`'s pre-lock spec/handle TOCTOU, pushed, **then** the bot
    flagged the identical bug in `get_readout_mode` the next round. Getter/setter pair —
    should have been one commit.
  - Fixed the *sync* `set_connected(false)` dropped-disconnect-during-homing, pushed,
    **then** the bot flagged the *async* `disconnect()` → `start_connection_task(false)`
    route with the same drop. Both disconnect entry points share the flag — should have
    been one commit.
  When you touch one enumerator/getter/setter/entry-point, `grep` the sibling family
  (`enumerate_*`, `get_*`/`set_*` for the same property, every `disconnect` route the
  router can dispatch) and fix or dismiss each **before** the push, naming them in the
  writeup so the sweep is auditable.
- **A new invariant must be applied everywhere it is read/written, at once.** If a fix
  establishes "X only changes under lock L" (e.g. a camera's exposure state
  under its lock), grep every read and write of X and bring them all under L in the
  same change — a partially-applied invariant is worse than none.
- **Re-run the [concurrency checklist](#driver-concurrency--lifecycle-read-before-writing-a-driver)
  over the changed lines *and their siblings*** each round, not just at authoring.
- **Verify a suggested fix before applying it verbatim** — even the reviewer's; one
  bot-recommended race fix was itself a use-after-close.
- **"Approved" is not a final stop signal.** The review bot is non-deterministic and
  has re-opened PRs it approved. Treat *"no confirmed bugs + ConformU 0/0/0 + all
  gates green"* as the merge bar, not a literal zero-finding run.

### Device firmware / SDK version: web UI only, never `DriverInfo`

Two **separate** optional hooks, both default `std::nullopt`:

- `AlpacaDriver::get_device_firmware()` — the **device's own hardware firmware**
  (a mount/handset firmware version, a camera's on-board firmware, etc.).
- `AlpacaDriver::get_device_sdk_version()` — the **vendor SDK/library version**
  the driver links against (a host software version, not a hardware property).

Keep them distinct — do NOT report an SDK version from `get_device_firmware()`;
that mislabels a library version as firmware (e.g. ZWO's ASI SDK has no device-
firmware API, so a ZWO camera reports only `get_device_sdk_version()`). The
management `configureddevices` response adds per-device `Firmware` / `SdkVersion`
fields only when the connected driver returns each value, and the web UI renders a
"Firmware" / "SDK Version" row only when present. **Neither goes in the ASCOM
`DriverInfo` string** — it stays clean for NINA / other Alpaca clients (the QHY
camera's pre-existing SDK-in-`DriverInfo` is grandfathered; do not copy it).
`DriverVersion` always stays the AlpacaBridge software version. Both hooks must be
cheap and non-blocking: protocol drivers whose firmware getter does live serial
I/O must cache the value at connect and return the cached copy; SDK drivers return
the static SDK version directly. Where a vendor SDK exposes both (e.g. SVBONY:
`SVBGetCameraFirmwareVersion` for firmware), report each via its own hook. Return
`std::nullopt` when disconnected and the value is unknown.

**Guard the cache with a DEDICATED narrow mutex, never the coarse driver
`mutex_`.** A driver not yet converted to the getters-never-wait rule
([decision 0016](../../docs/decisions/0016-getters-never-wait-on-device-io.md))
has `set_connected()` hold the driver `mutex_` across the
entire multi-second connect (SDK open, serial handshake, site/time sync). If
`get_device_firmware()` takes that same `mutex_`, a `/management/v1/configureddevices`
poll arriving mid-connect blocks the HTTP thread for the whole connect. Add a
separate `firmware_mutex_` + `firmware_cache_`, populate it at connect and clear
it at disconnect (both under `firmware_mutex_`), and read only it from the getter
(WandererCover caches in the protocol wrapper; Gemini/SVBONY/SynScan/Celestron use
a `firmware_mutex_`). Do NOT consult `connected_` in the getter — rely on the
cache being empty while disconnected, so there is no atomic-vs-mutex ordering bug.

### Cache-backed reads must track link health (issue #237)

A driver whose reads are served from a cache that a background reader fills (streamed status
frames, or a reader thread that re-polls on staleness) has a failure mode ConformU never sees:
the serial link dies (USB re-enumeration, unplugged cable, port stolen) and the cache is served
unchanged forever. The PDH ADV3 served byte-identical voltage/humidity for 30 minutes with
`Connected` true, and only a write surfaced the truth as `EIO`; the failed poll was a DEBUG log.
Rules, applied to every cache-backed serial driver (Gemini PDH, WandererBox/Cover/SFW):

- **Tie cache validity to the link.** A status-frame cache is only as good as the link that
  fills it. Latch a *link fault* after a small threshold of silence (PDH: 3 consecutive `>G#`
  polls with no frame, ~6 s; streaming Wanderer devices: 10 s without a frame via
  `util::StreamLinkHealth`), clear `valid` on the cached state, log the latch at ERROR (with
  the last `read()` errno when there was one) and the recovery at INFO. Never leave the only
  reaction to a failed poll write at DEBUG.
- **Refuse to serve a faulted cache.** Value reads AND writes throw `DriverException`
  ("<device> communications compromised: <reason>", the iOptron `device_faulted_` vocabulary),
  *commanded values included*: "what we last asked for" is no more trustworthy than the stale
  frame once the device is unreachable. Use `DriverException`, not `NotConnected`: `Connected`
  stays true while the fault is young (past `util::kLinkStalenessBound` a driver that adopted [decision 0009](../../docs/decisions/0009-link-loss-and-relink-policy.md) drops it) so `NotConnected` would contradict it.
  Where ASCOM has a word for "unknown" (`CoverState`/`CalibratorState::Unknown`) return it
  instead of throwing on the read; commands still throw.
- **Static metadata keeps answering** (names, descriptions, ranges, `CanWrite`, driver-side
  filter names/offsets) — it does not depend on the device. `DeviceState` then degrades to
  an empty list without `TimeStamp` through the base class's per-id try/catch when no
  operational values remain (the ASCOM read-all FAQ).
- **Recovery is automatic**: keep polling/reading at the normal cadence while faulted so the
  first frame clears the latch without a reconnect (a hub that answers again; on a driver that
  adopted decision 0009, the Gemini PDH, a re-plugged adapter is a hangup and a lost link instead).
- **Test it hardware-free** with the pty fakes: `set_muted(true)` (hung MCU, healthy fd) and
  `sever_link()` (master closed: writes fail with EIO, reads return 0 at once) — `tests/fake_serial_streamer.h` for any
  streaming device, `fake_gemini_pdh.h` for the polled one. Assert: fault latches within the
  threshold, `Connected` still true, static metadata OK, nothing on the wire while faulted,
  and the next frame restores service. On a driver that adopted decision 0009 (the Gemini PDH and the
  WandererAstro streaming drivers) only `set_muted(true)` faults; `sever_link()` is a lost link instead
  (`Connected` false at once; the exception below).
- **Exception: a removed device node is a lost connection, not a fault (issue #445,
  Sky-Watcher direct driver).** A quiet link can come back on the same fd; a node that is gone
  cannot (the fd's link count is 0, writes fail `EIO`, and the held fd keeps the kernel from
  reusing `/dev/ttyUSB0`, so the replugged adapter enumerates as `ttyUSB1`). There
  `get_connected()` asks `SkyWatcherProtocolWrapper::link_alive()`, which compares the
  configured path's `stat()` with the node opened at connect (no I/O, never waits on an
  exchange) and closes the dead fd when it can; operations throw `NotConnected`; and a
  `Connected=true` against the lost link reconnects instead of hitting the idempotency return.
  `EIO`, `ENXIO`, `ENODEV` or `EBADF` from a write or read on the link's fd also counts as loss,
  even before the node lookup reflects it: a tty returns those only when its device is gone or
  the fd is unusable. Silence with the node still present keeps the rules above. On a serial link
  `util::SerialLink` owns that verdict (#2262): its `read()`, `write_all()` and `read_until(SerialLink&, ...)` classify
  every failure with `util::is_serial_loss_errno()`, set a lock-free `lost()` once and keep the text that set it
  (`fault()`, "Serial link lost (errno N)") across the wrapper's port-release `close()` until a new link is moved in or
  the wrapper calls `clear_loss()` on Disconnect; the wrapper still closes the port under its own I/O lock. Every
  serial wrapper reads its errno verdict from the link since #2262 (OnStep was the last); a wrapper that also loses its
  link with no errno (a removed node, a stale fault) keeps its own published latch and reason on top of it. A
  request/response wrapper (no poll and no reader, so an idle pull fails no exchange) also calls the link's
  `note_unplugged()` from its `link_alive()` since #3481: it `stat()`s the path against the node the fd opened (device
  number and inode), with no I/O and no wrapper lock, and on a node that is gone or re-pointed latches the same
  verdict, "Serial link lost (device node gone)"; only the call that latched stamps, logs and releases the port, with a
  `try_lock` of the I/O lock (an exchange that holds it meets the dead fd and releases it itself). The Gemini flat
  panels, QHY CFW3, WandererRotator, iOptron iEFW, iEAF and iFR and the PrimaLuceLab focuser and rotator do (on the rig
  the Gemini panel had read `Connected` true for 15 s after a pull); a polled wrapper finds a pull within its poll
  period without it. The QHY Q-Focuser follows the same
  shape since #527, detected on its next transaction (request/response, no reader thread) with a
  lock-free latch the getter reads (the link's `lost()` since #2262); since #1310 that transaction is the state poll
  (250 ms), because the getters are served from a snapshot and make none. OnStep follows the Sky-Watcher shape since #1241
  (`OnStepProtocolWrapper::link_alive()`; pty tests in `test_onstep_link_loss.cpp`), and over its TCP network link
  since #2220, where a hangup of the connection is the evidence (`OnStep network -` cases in the same file). The ZWO EAF follows it since #1500 for its
  SDK: `NotConnected` from a per-device call (`EAF_ERROR_REMOVED`, `CLOSED`, BLE disconnect, `INVALID_ID`) drops `Connected`
  at once, and the next Connect rebinds by serial ([ZWO](zwo.instructions.md)); since #1666 a status fault standing past
  `util::kLinkStalenessBound` is a lost link too; the ZWO EFW filter wheel and CAA rotator have the same shape since #1668. The ZWO camera drops `Connected` at once the same way since #1667
  (`ASI_ERROR_CAMERA_REMOVED`, `ASI_ERROR_CAMERA_CLOSED`, `ASI_ERROR_INVALID_ID`, a status or temperature read included; its
  exposure retry stops at the first one), and on a generic failure from a camera the SDK no longer enumerates (a bare
  cable pull, which ASI SDK 1.41 answers with no removal code), with no staleness bound; its dew heater switch drops
  `Connected` on its next call. The QHY integrated filter wheel drops it on `QHYCCD_ERROR_DEVICELOSE` from its own call since #1985
  ([QHY](qhy.instructions.md)), and the SVBONY camera on `SVB_ERROR_CAMERA_REMOVED` or `SVB_ERROR_CAMERA_CLOSED` from a
  device call since #1986, its exposure body included (`SVB_ERROR_INVALID_ID` is not evidence; unverified on hardware,
  [SVBONY](svbony.instructions.md)). The Player One camera drops it on `NotConnected` from a device call since #3254
  (`POA_ERROR_NOT_OPENED`, `DEVICE_NOT_FOUND`, `ACCESS_DENIED`, and since #3639 `POA_ERROR_INVALID_ID` on a per-device
  call, which a pulled camera answers once anything re-enumerates; `POAOpenCamera` keeps `InvalidValue`) or on the `-300`
  temperature sentinel, and its thermal switch the same way at once since #3639 ([Player One](playerone.instructions.md)).
  Where an SDK answers a pulled device's reads from the open handle with success (the ToupTek AAF, AFW and thermal switch,
  #3635; the Player One heater and fan, #3639), a polled status refill ends with one read the SDK does fail or flag for a
  gone device (the ToupTek firmware read, the Player One temperature sentinel), asked once at connect and skipped for a
  model that refuses it, so a refusal is never taken for a pull. A second owner of a shared open whose close counts opens, not owners (the QHY
  wrapper's `close_camera()`), releases its reference exactly once, at the loss or the Disconnect, whichever comes first:
  a second release drops the other owner's reference. The Astroasis focuser follows it since #1756
  (`AstroasisProtocolWrapper::link_alive()`, a lock-free latch set by a HID write or read error on the next transaction, which is the
  state poll; `test_astroasis_focuser.cpp`, `a removed transport drops Connected at once`). The Gemini PDH follows it since
  #1987 (`GeminiPdhProtocolWrapper::link_alive()`: a hangup on the reader's read or `EIO`/`ENXIO`/`ENODEV` on a poll or
  command write, and a #237 fault standing past `util::kLinkStalenessBound` on the task clock; the reader, the one thread
  that reads the fd, releases the port; the `[link-lost]` cases in `test_gemini_pdh_switch.cpp`). The WandererAstro cover, SFW
  wheel and box follow it since #1988 (`link_alive()`: a hangup on the reader's read or `EIO`/`ENXIO`/`ENODEV` on a
  write is a lost link at once, and a stream fault standing past `util::kLinkStalenessBound` is one too,
  `StreamLinkHealth::fault_stale()`; the reader clears the cache, stops and releases the port, and a writer that meets
  the loss leaves the close to it), and the WandererRotator since #1989 (a hangup on a command write or a move monitor
  read; no latch, request/response). Tests: `sever_link()` on
  `fake_skywatcher_serial_board.h`, `[skywatcher][serial][connected]`; `fake_serial_streamer.h`, `[wandererastro][link-lost]`.

### Reconnect must not self-deadlock: `disconnect_locked()`

A protocol wrapper's `connect()` that re-uses an existing connection typically
does `lock(mutex_); if (connected_) disconnect();` — but if `disconnect()` also
locks `mutex_`, the non-recursive `std::mutex` **deadlocks** on reconnect (user
changes a port and clicks Connect while connected → hangs the connection thread →
hangs the server). Split it: a `disconnect_locked()` with the teardown body and NO
lock (caller must already hold `mutex_`), and a public `disconnect()` that locks
and delegates. `connect()` calls `disconnect_locked()`; external callers call
`disconnect()`. All protocol wrappers follow this (gemini/ioptron/synscan/
celestron/bisque/zwo-mount).

### A driver owns its link: no shared wrapper object (#3906)

A mount driver owns its protocol wrapper as a member and never reaches one through `instance()`. Its destructor joins
every thread that uses the wrapper before the members are destroyed. While the iOptron, Celestron NexStar and SynScan mounts shared one wrapper per
process, a second configured entry closed the port, sent stops and commands to the mount, and cleared the loss of the
entry in use.

- A vendor that allows one mount per bridge keeps which wrapper has the link in a `util::SingleLink`
  (`util/single_link.h`). `connect()` holds its `connect_mutex()` before the wrapper's own lock and throws when another
  wrapper is the holder; `disconnect_locked()` releases it after the port closes, on a lost link too. A refused Connect
  changes nothing on the mount in use.
- An owed stop (`util::RelinkMotionStop`: after a lost link, or a stop that no check has verified, #4029) belongs to its
  own driver. A refused Connect and a Disconnect keep it, the entry's next successful Connect sends it, and it never goes to another entry's mount. It ends with the
  driver when the entry is removed; the loss is in the log.
- Bisque still shares its wrapper and checks a session number on connect, close and `link_alive()`.
- Tests: the `#3906` scenarios in `mount_scenarios.h` and `test_single_link.cpp`.

### Arduino-class serial devices reset when the port opens (QHYCFW3)

A USB-serial bridge (CP2102, CH340, FTDI) asserts DTR on `open()`, and an
Arduino-class MCU behind it (ATmega328P with the auto-reset capacitor) reboots
on that edge. The QHYCFW3 then homes for ~17 s and emits one status byte;
everything written before that byte is discarded, and clearing HUPCL before
`close()` did not stop the next open from resetting it. Symptoms on the bench
read exactly like a protocol bug: motion on every open, a single stray byte
that arrives a fixed time after the open regardless of what was sent, no reply
to any query. Rules: (1) before assuming a dead protocol, log the time of each
inbound byte relative to the OPEN, not the last command; a constant offset is a
boot, not a reply; (2) the wrapper's `connect()` waits for the boot byte with
a bounded timeout and proceeds at once when it lands (`Cfw3ProtocolWrapper`
is the reference), the sync `Connected=true` path holds a
`transition_mutex_` because the connect is now multi-second (#528), and the
wrapper HOLDS the fd across logical disconnects so a reconnect never
re-opens the port: **ConformU abandons a Platform 7 `Connect()` after 5 s of
`Connecting`** ("The Connecting to device operation exceeded its 5 second
timeout", CFW3 run 1), so any connect that costs more than that on every call
fails the suite outright, and a boot paid once per process and never again
is the only shape that passes; (3) an
auto-detect probe of such a device resets everything on the same chip class,
so filter candidates by descriptor, warn in the log, and recommend an
explicit port in the UI; (4) a device with a hardware control-mode switch
(the CFW3's USB vs 4-pin button) can boot, home and emit its status on USB
while ignoring every USB command, so put the switch in the connect refusal
message and check it before debugging the parser.

### Joinable thread members on failure paths

- **A `std::thread` member that a failure path leaves joinable is a
  `std::terminate()` waiting for the destructor** (`Server`, issue #402). The
  shape: `start_async()` creates the thread, the thread's entry point fails
  early and sets `running_ = false`, and `stop()` early-returns on
  `if (!running_)` without joining. Nothing is wrong until `~Server()` destroys
  a joinable thread, or until a retry assigns over it — both call
  `std::terminate()`, so a recoverable failure (a port already in use) became
  an abort at a point far from its cause, and the caller's own `is_running()`
  check correctly said false and did not help. **Join on every path out,
  including the one that thinks there is nothing running**, and join before
  re-assigning. Audit any `if (!flag) return;` at the top of a teardown method
  for the same shape.
