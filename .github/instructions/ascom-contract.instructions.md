---
applyTo: "AlpacaCore/src/**,AlpacaCore/include/**,AlpacaCore/tests/**,AlpacaHTTP/src/**"
---

## ASCOM contract rules shared by drivers

Shared rules for every vendor, moved verbatim from `AGENTS.md`, which keeps the
core rules and routes here. A rule that applies to a second vendor belongs in
the matching shared file, not in a vendor file.

### Telescope Park / MoveAxis(axis, 0) are asynchronous initiators (all drivers)

ConformU 4.5 times `Park` (and every ITelescopeV4 initiator) against the 1 s STANDARD
target and completes it by polling `AtPark`/`Slewing`. Never block through a park slew.
The proven shape (SkyWatcher, then SynScan / Celestron in issue #208, the Celestron and SynScan flow now one `util::run_park_slew()`; Bisque Park returns at once on its own `motion_op_` body since #2809, not `run_park_slew()`): snapshot the park target under the mutex, publish `slewing_cached_ = true` and a
`parking_` flag, then run the slew + completion poll + landing check + settle time + tracking stop (Sky-Watcher, SynScan and the default park position of an Alt-Az NexStar (#4114) stop tracking first, because the park position is fixed to the ground; a mount more than 600" off the park target fails the park; SynScan repeats the GOTO once first when the landing looks like the handset's #1105 miss, see [SynScan](synscan.instructions.md)) as a body in the driver's
operation slot (`util::AsyncOperation`, see Threads & shutdown in [driver-lifecycle](driver-lifecycle.instructions.md): the slot owns the thread, the reaping and the cancellable `ctx.wait_for()` between polls). `AtPark` and
`Slewing` flip in the same locked step (the public `Slewing` getter returns true while
`parking_`; the body polls the hardware through a separate `poll_hardware_slewing_locked`).
Park twice is a no-op; `Unpark`/`AbortSlew` during a park clear `parking_` (Unpark also
stops the axes; SynScan and Celestron supersede the body); disconnect and the destructor cancel + join through the slot. Keep any
pre-slew safety gate (Celestron alignment check) synchronous in `park()` so a refused park
still throws instead of silently never reaching `AtPark`. Drivers with native park commands
that return at once (iOptron `:MP1#`, OnStep `:hP#`, ZWO `:hP#`) need no task (OnStep has one for
a park or home that must first stop a running motion, or that the mount refused as in motion or
without a reason: OnStepX refuses it while an axis moves or brakes, so the call sends the stops or
the first try and returns, and a task waits for the mount to be still and parks or retries,
keeping a refusal for `Slewing`/`AtPark`/`AtHome`, #1430) — verified
on the iOptron HAE29C with ConformU 4.5.0 (Park 11.5 s of motion, initiator well under 1 s).
`MoveAxis(axis, 0)` must likewise send the stop and return; only add a background
stop-completion task (SkyWatcher) when the mount has a deceleration ramp longer than the
target. Hardware-free coverage lives in `tests/test_<vendor>_async_park.cpp` over
`FakeMountServer`: the fake must answer the alignment/position probes the driver gates on
(Celestron `J` → `1#`, SynScan/NexStar `e` → a parseable pair with Dec < 90°), or the park
is refused before the GOTO is ever sent.

### Sky-Watcher MoveAxis is sky-referenced (issue #297)

On the Sky-Watcher direct driver a positive `MoveAxis` rate on axis 0 moves the tube east (the reported RightAscension rises) and a positive rate on axis 1 moves it north (the reported Declination rises), in both hemispheres and on both pier sides, as `indi-eqmod` does. The hemisphere and Dec branch come from `sky_move_axis_rate_locked()`, which reuses `ra_axis_sign_locked()` and the pulse-guide Dec rule. A client needs no reverse toggle: NINA's "Primary Reversed" stays off. Goto, tracking and guiding are unchanged. Tests: `test_skywatcher_pointing.cpp`, `[moveaxis]`.

### A Tracking write during a MoveAxis wins (all mount drivers)

A driver that puts Tracking back when a jog ends puts back the client's last Tracking write, not the state the jog
found, when the client wrote Tracking during the jog (owner decision 2026-12-28, #4169; the same rule as #4048 on
Sky-Watcher). This holds for MoveAxis(axis, 0) and for a Disconnect. ASCOM says only that a zero rate returns the axis
"to the previous tracking state" and nothing about a write during the jog.
The Sky-Watcher direct driver stops both motors on Disconnect, including the RA tracking drive.
See the [driver audit and simulated checks](../../docs/tracking-during-move-axis.md) for #4215.

### iOptron MoveAxis signs (issue #2424)

The iOptron mount follows the same convention. A positive rate on axis 0 sends `:mw#`, which iOptron labels "RA+": the reported RightAscension rises and the tube turns east. A negative rate sends `:me#` ("RA-"). The letters mislead, but the sign is backed by three sources: iOptron's RS-232 v3.10 labels, the GOTO trim, where `:ZQ` ("RA-") lowers RA on the HAE16 and HAE29C, and INDI's finding that `:mw#` raises RA on a CEM120 (indilib/indi `91bda0d00`). A positive rate on axis 1 is meant to raise the reported Declination on both pier sides. The driver sends `:mn#` when the `:GEP#` pier digit is 0 and `:ms#` when it is 1, through the Dec pulse-guide polarity (`dec_guide_inverted_`, `should_flip_dec_for_pier_locked()`). The HAE29C rig check of #2424 (2026-11-20, over USB and over Wi-Fi) confirmed both signs on both pier sides: a positive rate raised the reported RightAscension (the tube turned east) and the reported Declination (toward the pole), sending `:ms#` at pier digit 1 and `:mn#` at pier digit 0. The southern hemisphere is untested on any rig. NINA's "Primary Reversed" stays off. Tests: `test_ioptron_telescope.cpp`, `[moveaxis]`; the fake steps its position on each arrow command (`fake_ioptron_mount.h`).

### Rainbow Astro MoveAxis signs (PR #3622)

The Rainbow Astro RST driver follows the same convention. A positive rate on axis 0 sends `:Me#` (RightAscension rises) on both pier sides. `:Ms#`/`:Mn#` are mechanical Dec-axis directions, so a positive rate on axis 1 sends `:Ms#` on the `pierWest` branch of the `:CY#`-less-`:CG3#` rule and `:Mn#` on `pierEast` (`dec_wire_direction()`), the same choice PulseGuide North makes. While the mount has not answered `:CY#`/`:CG3#` the branch is the one last read, else predicted from the hour angle (the DestinationSideOfPier rule, one WARN per connection). Tracking past the meridian, a Sync and a MoveAxis on axis 0 keep it; a MoveAxis on axis 1 through a pole turns it over (#3986, the 12 h jump of the reported RA; seen on the fake only); it is predicted again only when a driver GOTO, Park or FindHome ends (landed, or failed or stopped after it moved); with that unknown too (no site or mount clock), axis 1 is refused `DriverException` before anything is sent. The RST-135 ConformU run (2026-12-21, firmware 260319, 45.9 N) confirmed the Dec sense through PulseGuide on both sides; ConformU's MoveAxis tests check only that the axis moves and stops, so the MoveAxis sign has no direct rig check yet. PulseGuide North/South and MoveAxis axis 1 are unverified south of the equator; the connect logs one WARN for a southern site. Tests: `test_rainbowastro_telescope.cpp` ("MoveAxis axis 1 is sky-referenced on both pier sides", and "without :CY#/:CG3# the pier side is predicted from the hour angle" for both branches of the prediction); the fake moves Dec by the same rule (`fake_rainbowastro_mount.h`).

### TargetRightAscension and TargetDeclination are independent (all telescope drivers)

ASCOM treats the two target properties as separate: each getter must refuse a read
until **that property itself** has been written. The current Master Interfaces
documentation (revision 1.0.27) specifies `InvalidOperation`, and every backend answers it (#3921). A driver throws
it with `AlpacaException::asked_too_early()`, so that the router logs it at DEBUG; remotealpaca passes the upstream's
error on unchanged. Every driver therefore carries `target_ra_set_`
**and** `target_dec_set_`, each set only by its own setter. One flag for both is a
review-blocking regression — it was the original shape in all seven drivers and took two
passes to remove (#304, then #346).

While disconnected, a target read, `SlewToTarget`, `SlewToTargetAsync` and `SyncToTarget`
answer `NotConnected` before the unset-target error, in every backend (#2075).

Protect each target value and flag with the driver's mutex. The three target-consuming
operations snapshot both values and flags while holding it, then release it before calling
the coordinate operation that acquires the same non-recursive mutex.

The paths that legitimately define both coordinates at once set or clear both: the slew
and sync *coordinate* forms, the post-slew position-override and arrival reads, and the
connect/disconnect resets. A pulse-guide position estimate is internal state, not either
public target property (SynScan keeps it separately). `SlewToTarget`,
`SlewToTargetAsync` and `SyncToTarget` require the pair when supported: Celestron and SynScan were both missing that check on the
synchronous form, which one shared flag hid, since any target write made it pass.

Hardware-free coverage per driver: while connected, read each property before any write
and expect the backend's error above; write RA alone and check Dec still throws while RA reads
back, confirm supported `*ToTarget` calls refuse the half-set pair with the same error,
then write Dec and expect both. A driver whose setters write to the mount (iOptron) needs
the fake rather than a disconnected instance. Disconnected getters still return
`NotConnected` first.

### Equatorial slews require Tracking (all telescope drivers)

ITelescopeV4 raises `InvalidOperation` for `SlewToCoordinates`, `SlewToCoordinatesAsync`, `SlewToTarget` and
`SlewToTargetAsync` while `Tracking` is false (#775 SynScan, #1274 every other telescope
driver). The check runs after argument validation (`InvalidValue`) and the parked check, and before the driver cancels
or sends anything, so a refused slew leaves a park, goto or pulse guide in flight running. Read Tracking the way the
driver's own `Tracking` getter does, a commanded `Tracking=false` still in flight included, with two exceptions that do
not count as off: a motion state the getter cannot tell apart from Tracking off (iOptron `:GLS` reports a GOTO in
place of tracking, so its guard refuses only a stopped mount; guiding and a meridian flip read as Tracking true there
since #2186), and a retarget of the
driver's own slew still in flight (ZWO `:GU`, Bisque `IsTracking`: nothing says what they report during a GOTO).
Syncs and Alt/Az slews are exempt. A driver test of an equatorial slew turns Tracking on first; do not leave it off
and assert only that the slew threw. An Alt/Az slew test in a driver that refuses Alt/Az slews while Tracking is true
(ITelescopeV4; OnStep and the iOptron mount since #1377) turns Tracking off first instead.

### PulseGuide requires Tracking (all telescope drivers)

ITelescopeV4 raises `InvalidOperation` for `PulseGuide` while `Tracking` is false (#3909). `check_pulse_guide_state`
asks the driver's `check_tracking()` last, so a parked mount still answers `InvalidWhileParked`. The check:

- reads the Tracking the driver holds and asks the mount nothing: a guiding client sends a pulse every second;
- refuses only a known Tracking off. It never refuses on an unknown value, nor on one read while a motion of the driver
  runs (a GOTO reads as not tracking on some mounts), nor while a tracking restore is owed. The refusal of a pulse
  during a GOTO, Park or FindHome is a check of its own, after this one (Sky-Watcher checks its motion first; both
  answer `InvalidOperation`).

A driver test that pulses turns Tracking on first. A test of a pulse that ends with Tracking off turns it off during
the pulse.

### SlewSettleTime (all telescope drivers)

A slew is complete when the mount has landed and `SlewSettleTime` has passed (ITelescopeV4), so `Slewing` stays true for
the settle time ([decision 0022](../../docs/decisions/0022-hold-window.md) rule 6). A new driver holds a
`util::SlewSettle` (`util/slew_settle.h`), arms it where the GOTO lands and clears it on AbortSlew, on each motion
command other than a PulseGuide, at connect and at disconnect. A driver whose slew body waits after the landing does so
with `ctx.wait_for()` before it publishes the end, and a synchronous slew that waits on the client's thread uses
`util::wait_out_slew_settle()`, which a stop or a newer motion command ends. The driver's own waits for a
landing never read the settle time.
Every driver checks the value with `util::check_slew_settle_time()`: 0 to 300 s. A client waits for `Slewing` to read
false, so a longer time looks like a slew that never ends; 300 s is also the longest slew the drivers allow
(`util::kMaxSlewDuration`). The remotealpaca proxy passes the value on, because
the upstream mount owns the limit. A flip that a `SideOfPier` write starts is a slew too, so its end starts the settle
time (#4018). A Park, a FindHome and a MoveAxis have no settle time in this rule.
The settle time is the last step. A driver that checks the landing or restarts tracking itself does both first: a mount
that does not track drifts 15 arcsec each second, and the settle time is no part of the time limit of the slew (#4015).
`util::run_park_slew()` also checks the arrival before the settle time. It stops tracking after it. With
`stop_tracking_on_arrival` it also stops tracking before the check: a park position in azimuth and altitude, or in hour
angle, needs that, because a mount that tracks leaves it. The stop after the settle time stays: a mount that went silent
in it does not answer, and the Park fails.

A PulseGuide never ends the settle time: it runs in full (owner decision, 2026-12-24). ITelescopeV4 lets a driver refuse
a PulseGuide with `InvalidOperation` while `Slewing` is true, and says that `Slewing` must not be true during one, so
every driver refuses it in the settle time, before anything is sent and for a zero duration too (owner decision,
2026-12-27, #4113). A driver with a `util::SlewSettle` calls `util::refuse_pulse_in_settle_time()` after the checks of
`util/telescope_command_gate.h`. It also refuses the pulse between a status read that shows the GOTO stopped and the poll
that lands it, when `SlewSettleTime` is not 0: the settle time has not started yet. The remotealpaca proxy leaves the answer to the upstream mount. The
`SettleOutlastsPulse` scenario holds every mount with a sequence test to this.

### Telescope refusal order (all mount drivers)

A telescope member refuses in this order: argument (`InvalidValue`), connected, parked, link fault, tracking (#2257). A slew to valid coordinates that the driver itself refuses for a mount limit (altitude, pole, meridian) is `InvalidOperation` (ITelescopeV4, #3921), after the argument and connection checks. A refusal by the mount after the GOTO was sent keeps the vendor's own error. Out of range always throws `InvalidValue`; no mount driver clamps a client argument (drivers that still drift are listed in `kProbeExemptions` until their fix lands). The parked-against-fault order is per driver (Sky-Watcher checks the fault first). The contract sweep probes PulseGuide, MoveAxis, SlewToCoordinates(Async), the guide-rate setters (#2257) and SideOfPier, TrackingRate, the target setters, SlewToAltAz(Async), SyncToCoordinates, SyncToAltAz, the rate-offset setters and DestinationSideOfPier (#2287) disconnected, connected and parked; `kProbeExemptions` in `test_contract_sweep.cpp` lists each known failure (deleted by the fix) and each member a driver does not implement. A PulseGuide `Duration` above the driver's bound is `InvalidValue`, on a camera too; a driver whose hardware sets no bound of its own uses `kDefaultMaxPulseGuideMs` (60 s, `alpaca_defs.h`, #2292), and none clamps it.

The order lives in one module, `util/telescope_command_gate.h` (#2258): `check_pulse_guide`, `check_move_axis`, `check_equatorial_slew`, `check_guide_rate`, `check_tracking_rate`, `check_destination_side_of_pier` and the target setters' `check_target_right_ascension` and `check_target_declination` and the rate offsets' `check_rate_offset`, the Alt/Az members' `check_alt_az_slew` and `check_alt_az_sync` and `check_sync` for SyncToCoordinates (#2418), each also as an `_arguments` half and a `_state` half. The argument half takes the driver's `TelescopeCommandLimits` only: the protocol limits and the InvalidValue texts (each driver keeps its own words) are data, so a driver replaces its argument helpers with a limits value. The state half calls the driver's own connected, parked, fault and Tracking checks in order, through a checks object of the driver's, because those checks read the mount or its link (OnStep's `:GU#` read for an unread status, a fault check that closes a stale link); the parked-against-fault order per member family, the MoveAxis stop epsilon and whether a stop skips the fault check are limits too. The gate does no I/O and takes no lock. All nine mount drivers call it: OnStep, Sky-Watcher, NexStar, SynScan, iOptron, ZWO AM, Bisque, Celestron CGX and Rainbow Astro; the seven that implement a TrackingRate write call `check_tracking_rate` for it (Sky-Watcher and CGX its argument half only, NexStar and SynScan do not implement the write). All nine call `check_destination_side_of_pier_arguments`; NexStar, SynScan, ZWO AM and Rainbow Astro also call its state half, and the other five keep their own state checks for it (Sky-Watcher and CGX check no fault there, OnStep refuses a fault in its read text, iOptron serves it through its cache helper, Bisque checks the link in its served frame). All nine call the target setters' argument halves; SynScan, iOptron, Bisque and Rainbow Astro also call `check_target_state`, and the other five keep their own state checks for them (NexStar, OnStep and ZWO AM store a target while disconnected, Sky-Watcher checks writability, CGX refuses a parked write and checks no fault). The two drivers that implement the rate-offset writes, Sky-Watcher and OnStep (10.30d and later, #3815), call `check_rate_offset_arguments` and keep their own state checks, because each runs one more check inside the gate's connected, fault, TrackingRate order: Sky-Watcher the site (decision 0019) after the fault, OnStep the firmware (`PropertyNotImplemented` before 10.30d) before it. The argument check also applies on read-only OnStep firmware. The three drivers that implement the Alt/Az slews, OnStep, iOptron and Rainbow Astro, call `check_alt_az_slew` (Rainbow Astro its two halves) for both forms, and OnStep, the one that implements SyncToAltAz, calls `check_alt_az_sync`; the gate adds a site check (the conversion to RA/Dec needs it) after the fault, or right after the connection check where the driver's limits say so (iOptron), and a slew's Tracking-on refusal last. All nine call `check_sync_arguments` for SyncToCoordinates; NexStar, SynScan, iOptron, ZWO AM, Bisque, OnStep and Rainbow Astro also call `check_sync_state`, its parked-against-fault order in `sync_order` (ZWO AM in `sync_to_pair()`, after its own connection check and the target store, where its parked check ran), and Sky-Watcher and CGX keep their own state checks for it (Sky-Watcher checks writability and then the site and a running MoveAxis after the parked check, CGX the site between connected and parked). The sync bound (`util::check_sync_bound`) stays the driver's, after the state half.

The motion guards that make telescope motion fail closed live in one module, `util/motion_guards.h` (#2405), and every threshold they use lives in `util/motion_policy.h` (a driver's own stop budget aside), next to `kRelinkMotionPreserveWindow`, `kClientSilenceStopInterval` and `kMoveAxisSilenceStopInterval` (the silence interval while a MoveAxis runs, see the `moveaxislease` section below); a driver that adopts a guard keeps no copy of its own. The guards are the verified stop (`run_verified_stop`: status "no motion" alone never verifies, two position reads `kStillSampleSpacing` apart must agree within `kStillToleranceArcsec`, at most `kStopResendRounds` stops, at about 0, 1 and 2 s (a round is `kStopVerifyBudget` / `kStopResendRounds`, 1 s), and a failure once the check's budget has passed, `kStopVerifyBudget` (3 s) unless the driver passes its own (OnStep, from its base slew rate, see `onstep.instructions.md`; a longer budget only keeps the check watching after the last stop), else `Slewing` raises `kStopNotVerifiedText`; a round end (a resend or the failure) that falls while the status reads stopped and the last position read agreed with the earlier one waits for the next read, up to `kStillPairGrace` (1 s) after the earlier read, so slow reads do not fail a mount that stopped (HAE29C over Wi-Fi, 2026-12-05); a driver whose initiators supersede the check only once they hold the wire sets `StopVerifyHooks::resend_deferred`, which holds a due resend while a motion command waits), the slew deadline (`slew_time_budget`) and the MoveAxis cap (`validate_move_axis_time_limit`), both enforced by `enforce_motion_deadline`, which runs the verified stop; the landing gate (`LandingGate`: a still mount more than `kLandingFarMissArcsec` off its target on the sky is an error, a moving one never is); `kLandingFarMissArcsec` is the one 600 arcsec far-miss bound in every mount driver (#2701): Bisque, NexStar and SynScan judge landings with `LandingGate`, OnStep compares the bound on one polled frame (`judge_landing_locked`, with no stillness pair), and iOptron, Sky-Watcher and ZWO AM compare it in their own landing code; every one of them measures the miss with `landing_miss_arcsec` (#4147), the distance on the sky, because near the pole a large RA difference is a short distance; `axis_movement_arcsec`, the raw angle of the axis, is only for "did the axis turn" (`StillnessCheck`, a check that the mount left its start), never for the distance from a target; and the Celestron Park arrival check and the SynScan refine limit use the same bound), the sync bound (`check_sync_bound`, InvalidValue) and the relink stop (`RelinkMotionStop`), which holds the stop a relink owes (#2700). Each is a clock-free value or a free function over the driver's callbacks: it takes no driver lock and does no I/O of its own (decision 0016), waits only through the slot context on the task clock (decision 0005) and sends nothing once superseded (decision 0006 rule 6).

The table lists guard calls and types used in each telescope driver. A dash means the driver has no direct use in that column. The deadline helpers also run the shared verified stop when the deadline expires.

| Driver | Stop verification | Deadline and budget helpers | Landing | Sync bound | Relink stop |
| --- | --- | --- | --- | --- | --- |
| Bisque | `run_verified_stop` | `run_motion_deadline`, `enforce_motion_deadline`, `slew_time_budget`, `park_time_budget` | `LandingGate` | `check_sync_bound` | `RelinkMotionStop` for Abort and MoveAxis separately |
| Celestron NexStar | `run_verified_stop` | `run_motion_deadline`, `run_park_slew` | `LandingGate` and the Park arrival check | `check_sync_bound` | `RelinkMotionStop` |
| Celestron CGX | `StillnessCheck` in its own AbortSlew and Unpark stop rounds (#2411) | — | — | `check_sync_bound` | — |
| iOptron | `run_verified_stop` | `enforce_motion_deadline`, `slew_time_budget`, `park_time_budget` | `kLandingFarMissArcsec` with `landing_miss_arcsec` | `check_sync_bound` | `RelinkMotionStop` |
| OnStep | `run_verified_stop` | `run_motion_deadline` | `kLandingFarMissArcsec` with `landing_miss_arcsec` on one polled frame | `check_sync_bound` | — |
| Sky-Watcher | `run_verified_stop` | `run_motion_deadline`, `park_time_budget` | `kLandingFarMissArcsec` with `landing_miss_arcsec` | `check_sync_bound` | `RelinkMotionStop` |
| SynScan | `StopVerifier` | `run_motion_deadline`, `run_park_slew` | `LandingGate` and the refine limit | `check_sync_bound` | `RelinkMotionStop` |
| ZWO AM | `run_verified_stop` | `run_motion_deadline`, `park_time_budget` | `kLandingFarMissArcsec` with `landing_miss_arcsec` | `check_sync_bound` | `RelinkMotionStop` |
| Rainbow Astro | `run_verified_stop` | `enforce_motion_deadline`, `slew_time_budget`, `park_time_budget` | `LandingGate` | `check_sync_bound` | `RelinkMotionStop` |
| remotealpaca telescope proxy | `run_verified_stop` | — | — | — | `RelinkMotionStop` |

The MoveAxis cap runs in a slot per axis (#2651). iOptron checks the jog altitude while waiting and then calls `util::enforce_motion_deadline()`. The remotealpaca proxy (#2710) waits in its cap body and checks that this server still owns the axis before calling `util::run_verified_stop()`. A stop or AbortSlew may have ended the move. The Bisque slew deadline (the async slew's `util::slew_time_budget()`, the synchronous wait's 120 s, an unconfirmed slew) runs `util::enforce_motion_deadline()` on its own slot (#2699). `util::kMaxMoveAxisDuration` (60 s) is the one copy of the 60 s in those drivers and the default of the per-device MoveAxis cap (#2642: config key `moveAxisTimeLimitSeconds`, 5 to 300 s, read through `TelescopeDriver::move_axis_time_limit()`; the sync bound likewise, `maxSyncOffsetDegrees`, 1 to 30 degrees, default `util::kMaxSyncOffsetDegrees`, read through `max_sync_offset_degrees()`; both declared once in `catalog/motion_limit_fields.h`, set from the web UI per mount, and injected by each mount factory; the remotealpaca proxy keeps the 60 s), and a cap stop the mount ignores ends after the guard's three stops with the kept error, no endless retry. Every Park has a deadline on the shared slew budget, `util::park_time_budget()` (`slew_time_budget()` with no known rate, so the `kMaxSlewDuration` cap of 300 s; no mount driver knows its slew rate), and a park still moving then gets a verified stop on the guard's `StopVerifier` (#2824): the NexStar and SynScan Park in `util::run_park_slew()` (NexStar through its stop check, SynScan through its park failure stop), the Bisque and Sky-Watcher Park bodies through `util::run_verified_stop()`, the iOptron Park on its motion bound watchdog (`:Q#`, then the stop check), and the ZWO AM Park on its poll's motion bound. The OnStep Park keeps its own bound (#2296: from the mount's base slew rate, at least 20 minutes, report only), because a slow OnStep park takes longer than 300 s. The Celestron CGX Park is a home search (`run_home_operation`) and runs on the home-search bound below. A home search has no target distance, so it has its own shared bound, `util::kMaxHomeSearchDuration` (300 s, `util/motion_policy.h`, #2823), and a search still running then gets a verified stop: the Bisque FindHome body through `util::run_verified_stop()` with `Abort()`, the NexStar FindHome in its status poll (the failure stop, then its stop check), the Sky-Watcher AutoHome phases through `util::run_verified_stop()`, the iOptron `:MH#` go-to-home on its motion bound watchdog, the ZWO AM FindHome on its poll's motion bound, and the Celestron CGX home and meridian home route with the CGX's own stop rounds (#2411). The OnStep FindHome keeps its #2296 park/home bound, and the iOptron zero sensor search its own 120 s bound (#2420, #2432).

### Motion fails closed (all telescope drivers)

Every telescope driver keeps these rules; the motion guards above (`util/motion_guards.h`) and the raw-command policy below are where most of them live.

- A refusal is an error: a slew, MoveAxis or Park the mount refuses is reported to the client, never re-sent or re-aimed at another target (#2395, #2510).
- The driver never writes the mount's limits (altitude, meridian, horizon).
- A missing or unknown reply is not acceptance: a motion command the driver sends from its own members (a slew, MoveAxis, Park, FindHome, a stop) with no reply, or a reply the driver cannot parse, is a failure. On the raw `Command*` pass-through every read is answered on its own exchange, whatever `raw` says: `CommandBlind` sends an allowed read as an exchange and drops the reply, so a reply later than a blind drain cannot answer the next command (iOptron, ZWO AM, OnStep, NexStar and SynScan; Sky-Watcher direct always exchanges; #2103, #2858), and `CommandBool` reads its reply. iOptron, OnStep, NexStar and SynScan return true only for `1`; ZWO AM returns true for a reply that starts with `1`, `T`, `t`, `Y` or `y`. A read with no reply fails with the reply timeout.
- AbortSlew sends its stop before any check that can fail.
- MoveAxis at rate 0 does the same: neither a latched fault nor a status read that fails holds the stop back (#3905).
- **The cap and the jog flag of a MoveAxis go only once its stop is confirmed (#3905).** Confirmed means that the
  mount answered it, or, where the driver sends its stops blind, that the stop went out (iOptron also asks for a link
  with no latched fault). Position reads do not confirm a stop that was not sent: a jog slower than the still
  tolerance reads as still, so `util::run_verified_stop()` verifies nothing until one stop went out. A check that
  follows a stop its caller sent, and that can start after a failed one, passes that result through
  `util::caller_sent_first_stop()`; Sky-Watcher does not need to, because it reads the running bit of each axis,
  which a slow axis sets too. Two drivers wait until their stop check has verified the stop: SynScan after AbortSlew, and
  Bisque after AbortSlew and a MoveAxis stop (#3921). Until then Slewing reads true or raises the kept error, and the
  60 s cap still fires. A command that ends pulses only (Sync, Unpark) leaves the cap alone. SetPark is refused with
  `InvalidOperation` for as long as Slewing reads true, whoever started the motion and the settle time included
  (ITelescopeV4, #3921), so it never stores a passing position and the jog and its cap run on. Bisque is the
  exception: its Slewing covers only a slew of this session, so a GOTO from before a reconnect does not refuse it. A
  guide pulse does not refuse it, except on OnStep, whose firmware does, and on
  Rainbow Astro, whose driver does. CGX has no SetPark, and remotealpaca leaves
  the decision to the upstream. A command that replaces the jog (a slew, Park, FindHome) stops it before its own first
  exchange, because that command may be refused. Until the mount has taken that stop the jog keeps its flag and its cap,
  so a Disconnect in between stops the axis or owes the stop (#4014). Where the stop goes out blind, only an answer to a
  later command says so. A start whose reply is lost counts as a start. The `#3905` and `#4014` cases in `AlpacaCore/tests/mount_scenarios.h` hold every mount with a sequence test to this.
- A Disconnect stops a running MoveAxis (#3904), and so do a device removal and a service shutdown, which reach the driver only through its destructor: nobody is left to end the jog, and the MoveAxis cap goes with the session. The driver sends the stop of each jogging axis before the link closes, never a stop that would end a GOTO: an accepted GOTO runs on (Sky-Watcher direct, whose driver runs the GOTO itself, stops both axes). The stop is best effort with a short bound, so a silent mount does not hold up the Disconnect, and it takes the locks of any other exchange. A stop that could not be sent, was not answered where the protocol answers it, or went to a mount whose poll was failing is owed by the next Connect through the driver's relink stop.
- A stop that no check has verified when the session ends is owed by the next Connect too (#4029), which sends it first and verifies it; `Slewing` reads true until then. This is so for an AbortSlew of any motion that `Slewing` reports, also a GOTO that an earlier session or another client started, for a time limit, and the driver's own stop of a GOTO, Park or FindHome, whether the stop failed or the mount ignored it, and for a Disconnect and a lost link alike. The AbortSlew of a mount at rest is sent, but a Disconnect after it owes nothing, also when the stop was lost, unless the stop check then reads motion: the next Connect would stop a GOTO that another client started since. The same holds on NexStar for an AbortSlew while only a guide pulse runs, whose stop is still checked, and is owed when that check fails (#4122). The driver records an owed stop in its relink stop when it sends the stop (`util::RelinkMotionStop::owe()`; a MoveAxis cap through `util::MoveAxisCap::stop_begun()` at the Disconnect; a MoveAxis that cannot be sent verifies no stop, so a driver that then gives the jog a new cap keeps what `stop_begun()` read for the old one). Three things end the record: a verified stop; a GOTO, Park or FindHome of the client that the mount took after it or may have taken (`util::send_new_motion()`: the command went out, and its answer was lost or a Disconnect came first), also one that sends nothing because the mount already does it; and, only for a stop that went out, status polls that show the mount at rest by the test of the stop check (`RelinkMotionStop::note_poll()`), since a MoveAxis or a refused command can end the check with no verdict. A motion command that the mount refused, or that never went out, does not end the record. No poll ends the record of a MoveAxis stop on Bisque, or that of a stop that did not go out: a slow motion reads as still. A driver that takes the mount's answer to a MoveAxis stop as the stop has no check of `MoveAxis(axis, 0)`, so it owes that stop only when it failed, and when it ends a jog whose time limit has begun a stop that no check has verified (#4396): the mount ignored one stop, so its answer to the next proves nothing. The same holds for each other stop that ends such a jog with no check behind it: the axis stop that a GOTO, Park or FindHome sends first, and the stop of a new time limit that cannot start. The driver calls `owe()` with the time of the stop, before it clears the jog flag, and only when nothing is owed yet; it starts no check for it. A MoveAxis that went out does not end this record: status polls at rest do. The `#4029` and `#4396` cases in `AlpacaCore/tests/mount_scenarios.h` hold every mount with a sequence test to this.
- Every mount driver with a MoveAxis time limit keeps the record of a limit stop that no check has verified (#4396, #4408, #4421), and each one does it with one mechanism. While the failed limit stands, `Slewing` raises it until the next command and no poll ends the record: a Disconnect then leaves the stop owed, also when the mount has come to rest since (a maintainer decision), so the next Connect can stop a motion that another client started. What differs by mount:
  - Rainbow Astro, ZWO AM, NexStar and iOptron read `stop_begun()`, and the stop that ends the jog gives the record to the relink stop. SynScan keeps it with its unverified stops, and the Disconnect makes the relink stop from them. On NexStar, SynScan and iOptron a GOTO, Park or FindHome without an answer does not end this record, other than an older owed stop: the axis that ignored its limit may still turn.
  - OnStep notes the limit's stop per axis in `limit_stop_unverified_` when it goes out, and gives it to the relink stop when the jog ends.
  - Bisque checks each `MoveAxis(axis, 0)`, except during a slew, and owes the limit's stop from the moment that a later stop ends the jog. Only a verified `DoCommand(10)` (not an `Abort()` alone), or a slew, Park or FindHome that TheSkyX took, ends the record.
  - Sky-Watcher keeps it per axis in `limit_stop_unverified_`, apart from its other failed stops, until that axis is read at rest: by a check, before a new motion, at a Connect, or by a poll that began after the stop once the MoveAxis is over. The answer of the board to a later stop does not end it, and neither does a Disconnect.
  - Remote Alpaca keeps it per axis in `limit_stop_unverified_` and owes no other stop. A GOTO, Park or FindHome that the upstream took ends it, and so does a new MoveAxis with its own limit running, a stop of the next Connect that the upstream took, a stop that it refuses while `AtPark` reads true (#4022), or polls of a mount at rest: two still positions read after the stop, and `Slewing` false. `Slewing` false alone is no proof, since an upstream may not count a MoveAxis as a slew. No poll ends the record of axis 2, which the position does not show.
- Raw pass-through never carries motion, limit, site or time commands by default (#2818, below).
- A client treats a raised `Slewing` as a failed move.

A client reads which of these a driver keeps through the `motionsafety` action (below); the incident behind them is
[failure record 0017](../../docs/failures/0017-ioptron-refused-goto-counterweight-up.md).

**Raw Command\* pass-through (#2818).** `CommandBlind`, `CommandBool` and `CommandString` on a driver that forwards to its mount (iOptron, ZWO AM, OnStep, Sky-Watcher direct, Celestron NexStar, SynScan) pass only the reads on that protocol's list in `util/raw_command_policy.h`, whatever `raw` says. Anything else is refused with `InvalidOperation` and one INFO log line (a refusal is client-triggered, so never WARNING or above: [decision 0007](../../docs/decisions/0007-lan-surface-threat-model.md) rule 9): `"<Member> refused: '<cmd>' moves the mount or changes its limits, site or time; enable 'Allow raw motion commands' for this device in the web UI to send it"`. The check runs after the connection check (a disconnected driver still answers `NotConnected`) and before any I/O, and the driver sends the string the check returns: a read normalized to its whole frame, never the client's original. The lists match whole commands, never prefixes: a prefix such as `:G` would pass `":GLS#:MS2#"`, which the iOptron, ZWO and OnStep firmware split on `#` and run as two commands, and a Sky-Watcher board restarts its frame at a second `:`. Each entry cites its protocol document in the header.

| Protocol | What passes |
| --- | --- |
| iOptron | 17 whole commands from the v3.10 command language (`:GLS#`, `:GEP#`, `:GAC#`, `:AG#`, `:QAP#`, `:FW1#`, `:FW2#`, `:MountInfo#`, ...); the leading `:` is required, a missing `#` is added |
| ZWO AM | 40 whole bodies from protocol v2.1, its extension and the undocumented list, case-sensitive (`:Gh#` homed and `:GH#` DST differ); `:` and `#` are added. A late reply cannot reach the telemetry poll (#2103) |
| OnStep | 205 whole `:G` gets from the OnStepX reference and OnStep 4.24 `Command.ino`, cited by its pinned commit and not vendored (#2859) (`:GU#`, `:GVN#`, `:GX90#`, ...), and 13 other whole reads (`:h?#`, `:%BD#`, `:VH#`, ...); `:GX09#` and `:GX0E#` (they move the alignment-upload star index) and `:GXFA#` (4.x resets a counter) are refused, and so are focuser `:F*` and rotator `:r*` through the telescope |
| Sky-Watcher direct | `:` + one inquiry letter (`a b c d e f g h i j n s`) + channel `1` or `2`, no data, or `:q1`/`:q2` with `010000` or `000000` |
| NexStar | one of `E e Z z t w h V m J L p` alone, `K` + one byte, or an 8-byte `P` pass-through read (no data, 1-4 reply bytes, the command byte on the list for its device) |
| SynScan | the same single bytes and `K` echo, and of `P` only Get Device Version for the two motor boards |

**Override:** the per-device setting `allowRawMotionCommands` (default false), declared in each vendor's catalog schema and set only from the device's web UI form ("Allow raw motion commands"), never through Alpaca; the catalog factory injects it with `TelescopeDriver::set_allow_raw_motion_commands()`. While it is on, that device sends every Command\* string unchanged, as before #2818, and nothing it sends goes through the driver's motion guards. Bisque and Celestron CGX already refuse every Command\* with `MethodNotImplemented` and are unchanged. Tests: the `[raw-command-policy]` cases in `test_raw_command_policy.cpp` and each vendor's `[goto-safety]` raw-command cases.

### ASCOM exception vocabulary (pick the right one — ConformU checks it)

| Throw | When |
|---|---|
| `InvalidValue` | Bad argument / out-of-range id or index — **even while disconnected** (precedes the connection check). |
| `NotConnected` | Any operational property/method called while disconnected, with two exceptions. An ObservingConditions `SensorDescription` answers connected or not, as ASCOM asks (#3922): the description of a sensor the driver knows it has, `PropertyNotImplemented` for one it knows it lacks, and `NotConnected` only for a sensor it has not learned about yet (WeeWX, OpenWeather and Remote Alpaca learn their sensors from the feed or the upstream, and keep what they learned through a Disconnect or a loss). It never does I/O to answer. And a SafetyMonitor's `IsSafe` returns `false`, and does not throw, while its link is lost (Connected false after a link loss; never connected, connecting or disconnected by the client it still throws `NotConnected`), so a lost link never reads safe ([decision 0009](../../docs/decisions/0009-link-loss-and-relink-policy.md) rule 3, #1753). |
| `PropertyNotImplemented` | A property the hardware genuinely lacks (e.g. `Offsets` list, `SubExposureDuration`). A camera whose `CanPulseGuide` is false throws it for `IsPulseGuiding`, after the connection check, and never answers `false` (ICameraV4, #3922), and so does the Remote Alpaca telescope (ITelescopeV4, #4022); `DeviceState` then leaves the property out. |
| `MethodNotImplemented` | A method the hardware lacks (e.g. `PulseGuide` when `CanPulseGuide` is false). |
| `ActionNotImplemented` | `Action()` called with a name the driver does not list in `SupportedActions` (0x40C, ASCOM's `ActionNotImplementedException`). An unsupported `CommandBlind`/`CommandBool`/`CommandString` is `MethodNotImplemented`, not this. A `Command*` string a driver refuses by policy (a motion, limit, site or time command, #2818) is `InvalidOperation`. |
| `NotImplemented` | A generic unsupported action (e.g. `set_temp_comp(true)` with no temp-comp support) — never `DriverException` for "not supported". |
| `InvalidOperation` | Valid call, wrong state (e.g. changing readout mode/geometry mid-exposure), including a value the client can set and has not yet (the site, [decision 0019](../../docs/decisions/0019-connect-without-site.md); `UTCDate`). |
| `DriverException` | A genuine internal/driver failure, including a device that did not answer: a timeout, or a value only the device supplies (status, position, telemetry) that it has not answered since the connect (ASCOM: "Includes communication errors"; [decision 0010](../../docs/decisions/0010-snapshot-served-state.md) rule 8). Never `InvalidOperation` for a device that did not answer, and not a stand-in for any of the above. |

All map to HTTP 200 with a non-zero `ErrorNumber` — clients read the body, not the status.

**A Focuser `Move` outside `0..MaxStep` is the one out-of-range argument that is not an `InvalidValue`** (every focuser driver, #2028): ConformU's focuser tester moves below 0 and above `MaxStep` and expects the focuser to stop at that limit ("Move should fail gracefully by just moving to position MaxStep; it should not throw an exception"; an `InvalidValue` is logged as an Issue), so a focuser driver clamps the target to `0..MaxStep` after its connection check and sends the limit, and its `contract_sweep.h` entry is `with_clamping_focuser`. The iFR, iEAF, QHY, ToupTek and ZWO focusers threw `InvalidValue` until 2026-11-04 and passed anyway, because every ConformU release up to 4.6.0-rc.1 ran the range sweep (`Move - To 0`, `Below 0`, `To MidPoint`, `To MaxStep`, `Above MaxStep`, and since the fix `Halt While Moving`) only for a focuser with temperature compensation (ConformU `a226f298`, 2026-10-28, unreleased when the five were fixed); a focuser report made with 4.6.0-rc.1 or earlier on a focuser without `TempComp` proves one short move and `Halt`, nothing at the limits. The ZWO EAF still refuses every Move while the unit's stored max step is 0 and none is configured ([ZWO](zwo.instructions.md)).

A camera's "no image yet" answer (`ImageArray` before any exposure, or while one is still running) is an `InvalidOperation` the contract requires, not a fault: throw it with `AlpacaException::asked_too_early(message)`, so the router logs it at DEBUG instead of ERROR (issue #1167). Never use it for an `InvalidOperation` that reports a failed, stopped or racing exposure. The tier-2 contract sweep checks the first case on every camera fake.

### A cached thermal reading has an age limit (all camera vendors)

A camera that stops its thermal reads while an exposure runs (ToupTek, Altair and QHY: the SDK call can cost the frame)
serves the last good reading for `util::kThermalReadingLimit` (10 s, `util/thermal_reading.h`), counted on the driver's
task clock from that reading. After that `CCDTemperature`, and `CoolerPower` where the driver has it (QHY does not),
raise `InvalidOperation` through `require_current_thermal_reading()`, so a failed cooler does not read as cold, and
DeviceState omits the item (issue #3924). It is an `asked_too_early()` answer, because a client polls the temperature through a long exposure. Never add an
SDK call during the exposure to renew the reading. The first reading after the exposure serves again.

### Telescope refraction, site elevation and DestinationSideOfPier (all telescope drivers)

- `DoesRefraction` throws `PropertyNotImplemented` on read and write in a driver that neither knows nor computes refraction (ITelescopeV4). Never store the flag and read it back: it would claim a correction the driver does not apply. OnStep reads it from the firmware.
- `SiteElevation` throws `InvalidOperation` until the device config or a client sets it, never 0 m ([decision 0019](../../docs/decisions/0019-connect-without-site.md)).
- `SiderealTime` throws `InvalidOperation` until the driver knows the site longitude in this session: from the device config, a client write or the mount. Never compute it for longitude 0 or for the site of the last connection, which can be another mount (#3909). A `DestinationSideOfPier` that needs the hour angle answers `InvalidOperation` or `pierUnknown` then, never the side the mount is on now. `DeviceState` leaves the refused members out.
- `AxisRates` lists what `MoveAxis` takes, and `MoveAxis` refuses any other rate with `InvalidValue`; 0 is a stop and is in no range. A mount with fixed speeds lists one range of one rate for each (Bisque, #3909). Never round a client's rate to a speed the mount has.
- `ApertureDiameter`, `ApertureArea`, `FocalLength` and `SlewSettleTime` (read and write) throw `NotConnected` while disconnected, after the `SlewSettleTime` write's `InvalidValue` check; they are the client's values, so a latched fault does not refuse them. `set_aperture_diameter()` and `set_focal_length()` are not ASCOM members (ASCOM has no setter for either): the catalog factories and `updatedevice` (#2057) inject the configured optics with them, connected or not (the CGX backend still refuses them while disconnected; its factory passes the optics in its connection info), and a test reads the injected values through a seam, never the ASCOM getter. The contract sweep probes all five members.
- `DestinationSideOfPier` throws `InvalidValue` for RA outside [0, 24) or Dec outside [-90, 90], before the connection check.
- RA, Dec and site range checks, local sidereal time, the hour and degree wraps, the shortest RA delta and the destination pier-side rule go through `util/pointing.h` (`validate_ra`, `validate_dec`, `validate_ra_dec`, `validate_latitude`, `validate_longitude`, `local_sidereal_hours`, `wrap_hour_angle`, `pier_side_for_hour_angle`, and for a German mount whose controller keeps its side past the meridian `gem_destination_pier_side` and `gem_pier_side_reaches` with the `GemPierModel`/`GemPierLimits`/`GemPointing` inputs, #2179); a telescope driver never defines its own validator, sidereal-time, hour-angle-wrap or pier-side function, so the `InvalidValue` text is the same on every mount. Inline RA wraps and hand-written shortest-RA-delta code inside larger expressions (Celestron NexStar, iOptron, SynScan, ZWO) are not converted yet. Exceptions: CGX `cgx_local_sidereal_time_hours` builds on `gmst_degrees` and adds its own equation of equinoxes; CGX derives its pier side as the `CgxPointingSide` enum from the hour angle, not as an int; Bisque keeps a `detail::validate_ra_dec` forwarder to `util::validate_ra_dec` until its test call is removed.
- A `UTCDate` read the mount clock cannot answer throws `InvalidOperation` until a supported successful time write establishes it; the host clock does not stand in for the mount's (ITelescopeV4 `UTCDate`, the ASCOM time FAQ). Internal pointing fallbacks never initialize public UTCDate. Sky-Watcher's direct host-clock backend and the Celestron CGX direct USB backend (#2166), whose controllers store no time, follow [decision 0001](../../docs/decisions/0001-skywatcher-pointing-clock.md) instead: `UTCDate` reads the host clock that `SiderealTime` and pointing use. Bisque samples the remote TheSkyX computer clock only in UseComputerClock mode (see [vendor notes](bisque.instructions.md)).
- A mount that keeps its own clock writes the host clock into it only while `util::HostClockTrust::trusted()` (`host_clock_trust.h`: the kernel reports NTP sync, or this process saw a client UTCDate step or confirm the clock, a Sync Time, or a realtime step; a hardware-RTC boot does not count), and re-syncs it from `TelescopeDriver::on_host_clock_changed()`, which the server's 1 s timer calls on a step or on the trust edge (`Router::check_host_clock()`). The hook runs on the timer thread with no lock held: it is `noexcept`, does no I/O, joins nothing, never waits for a driver lock (a held one leaves the change pending), and catches what `AsyncOperation::start()` throws. It is not wait-free: `start()` itself can wait up to `kStaleReapTimeout` (2 s) when three replaced bodies are still running, as on a blocked link (#2432). iOptron (#2419), ZWO AM (its connect and its GOTO setup's time write), OnStep, Celestron NexStar and SynScan follow it: an untrusted connect skips the time write with one WARN and keeps the site writes and the mount-clock seed. `util::HostClockWriteGate` (`host_clock_write_gate.h`, #2480) owns the connect-time decision: each of the five holds one as a member, asks `may_write()` at connect (the trust check and the warn-once text, WARN for the first decision since `begin_connect()`, DEBUG after) and records a change its hook could not act on with `owe()`, taken by `take_owed()`; the wire write and the lock choreography stay in the driver ([decision 0013](../../docs/decisions/0013-designs-to-avoid.md) rules 2 and 5). A new mount with a clock adopts it. Each re-sync runs on its own operation slot, checks driver motion inside the write's own exchange and waits it out in `util::kHostClockResyncMotionPoll` steps for at most `kHostClockResyncMotionBound`, lets a client `UTCDate` write made after it was decided win (a write generation), and is drained by a disconnect. A hook that finds the transition lock held stores a pending flag that `set_connected()` drains after it unlocks, so a change is never lost. A hand controller that keeps a star alignment (Celestron NexStar, SynScan) is not re-synced while aligned, because a clock change shifts its pointing model: the re-sync asks `J` in its own write turn and sends no `H` when the hand controller is aligned or the query fails. Sky-Watcher direct and Celestron CGX keep no mount clock. `HostClockTrust` is separate from `HostClock`'s client-step flag, and an observed step never calls `HostClock::mark_stepped()`, which would write the unverified time into the hardware RTC.

### A failed async operation body keeps its error (all drivers)

The ASCOM async FAQ makes a failed async command (a goto, a slew, a cover move, an exposure) a failed
operation. The body keeps its error, and the device's completion property (`IsMoving`, `Position`,
`CoverState`/`CalibratorState`, `ImageReady`, `Slewing`, ...) raises it until the next command of that kind
or a reconnect clears it. Never log the failure and report done, and never answer the property with a live
read that invents a value. Clear the kept error in the connect/teardown path as well, and test each clear
site on its own. Precedent: the QHY CFW3 `Position` (`move_failure_`), the Gemini flat panel. A pulse that
stops short is a failed operation too: `IsPulseGuiding` raises it, and RightAscension and Declination leave out
the part that was not sent. A Park or FindHome whose mount stops without reporting parked or home has failed:
`Slewing` raises it once `util::kArrivalStatusGrace` passed with no such report (#3907). The ZWO AM5N Park is the
exception: that mount may never report parked, so the driver takes a mount that moved after the Park and then stopped
for parked ([ZWO](zwo.instructions.md), `kInfersParked` in `test_zwo_mount_sequences.cpp`).

### How Slewing reports a stop that is not verified (all native mount drivers)

The same three rules hold for each native mount (#4146):

- **A stop check that cannot start is a failure.** When the slot refuses the check of a stop that was sent, `Slewing`
  raises that the stop is not verified and why. Nothing tries the check again. The error stays until the next command
  or a reconnect, and a stop that was owed stays owed, so the next Connect sends it first. The rule for the stop of a
  mount at rest does not change (#4029, #4122).
- **`Slewing` reports both failures, the first cause first.** When a motion failed and its stop is then not verified,
  the driver appends the second text to the first (`add_stop_check_error_locked()` in most drivers) and never replaces
  the first.
- **The link fault comes first.** While a link fault is latched, `Slewing` raises it (decision 0009 rule 1). The motion
  failure is kept, and `Slewing` raises it once the link answers again.

### A Move whose reply is lost (focuser and rotator drivers)

When a Move went out and no usable reply came, the motor can be running (#3922). `IsMoving` reads true from that
moment, and the next poll measures the device and ends the state. A driver with no motion flag (QHY) ends it on arrival
or after its motion grace. A Move that the device refused, or that was never sent, throws and does not read moving. The
wrapper must tell the driver which case it is (QHY and Celestron throw `UnconfirmedCommand`, `error_handling.h`, only
for a lost reply), and a failed write is never reported as a missing reply. A driver on a `TtlStatusCache` drops the
cached frame after each Move and Halt, also when the call throws (`invalidate_on_exit()`).

Halt and Move hold one lock from the send to the write of the driver state. Without it, a Halt can write "not moving"
after a later Move has started the motor. A driver that numbers its motions (`motion_generation_`: iFR, PrimaLuceLab)
does not need that lock.

### A cover is reported as it is (CoverCalibrator drivers)

`HaltCover` on a cover with no stop command checks the connection, then throws `MethodNotImplemented` and changes
nothing: `CoverMoving` stays true until the motor stops. The pinned ConformU accepts that. With a stop command it is
sent on a faulted link too, sent again when unanswered (bounded, with no getter waiting on it), and throws with the
move still reported when the device never accepts it. `CoverMoving` and `CalibratorChanging` throw `DriverException`
after a failed operation and while the link is faulted, where `CoverState` and `CalibratorState` read `Error` or
`Unknown`; a member of a part that is not present stays false. The reasons are in [decision 0030](../../docs/decisions/0030-cover-move-truth.md).

### UniqueID is the router's stored ID (all drivers)

A driver does not build its `UniqueID`. The router assigns each configured device the ID stored
in its config entry (`uniqueId`; never changed once stored) through `AlpacaDriver::assign_unique_id()` before it
registers the driver. The router keeps a stored or client-sent ID that `is_keepable_unique_id()` accepts
(a version 4 UUID, or 12 to 128 printable ASCII characters that are not a device-number ID such as
`SkyWatcher_0`; `ZWO_UID_<hex>` and `my-rig-focuser-A` pass) and that no other entry holds; only an entry
with none, a device-number ID or a duplicate gets a minted UUID, once (decision 0018). The base
class's non-virtual `get_unique_id()` returns the assigned ID. A new driver
implements only `fallback_unique_id()`, which answers for a driver a unit test builds directly; never
key persistent state on the fallback. A driver that keys state on its ID (the rotator Sync offset)
reads `get_unique_id()`, or `assigned_unique_id()` while holding its own mutex. State saved under an
older ID built from a device number or SDK index moves in an `adopt_legacy_state()` override, which
the router calls only at the start that gives the entry its first GUID, never at connect: a device
configured later on the same number must not inherit it. State under an older ID that names the
hardware (a serial) may move at connect. Both use `RotatorSyncOffsetStore::load_or_adopt()` or its
equivalent. The reasons are in [decision 0018](../../docs/decisions/0018-persisted-unique-id.md).

### Name is brand and model (all drivers)

`get_name()` is the device's brand followed by its model, nothing after it: `Sky-Watcher EQM-35 Pro`,
`ZWO EAFN`, `QHY CFW`. Before the model is read it is the brand followed by the product family
(`ZWO EAF`) or the ASCOM device type (`Sky-Watcher Telescope`; never `Mount`). A model string from an
SDK or a device goes through `util::branded_name(brand, model)` (`alpacacore/util/device_name.h`), which
adds the brand only when the string does not start with it, and an SDK's ` (...)` connection-mode qualifier
(libgphoto2's `(Control)`) is dropped with `util::without_qualifiers()`. A connection path, protocol, board revision,
calibration state or host camera goes in `get_description()` (no device I/O), which the web UI shows; two
drivers reaching one device (EQMOD and SynScan on one mount) give it the same name. A camera-attached dew
heater or thermal switch is the camera model plus `Dew Heater` or `Thermal Switch`. A new vendor adds its
brand to `name_brands_of()` in `test_contract_sweep.cpp`, whose two name cases check every driver. The
reasons are in [decision 0024](../../docs/decisions/0024-device-names.md).

### Description is at most 64 characters (all drivers)

ASCOM limits `Description` to 64 characters on every device interface, so that it fits one FITS header line. A fixed
text is written short enough for its longest variant. A text with a port path or a serial goes through
`util::describe_device()` (`alpacacore/util/device_description.h`), which leaves out a part that does not fit;
`util::short_port_name()` cuts a by-id path to its link name. Firmware goes in `get_device_firmware()`, not here.
`test_contract_sweep.cpp` checks every driver's disconnected text. Still longer in some states: the iOptron mount with
its altitude limit warning, and a connected remotealpaca device, which passes the upstream's text on.

### Action names are case-insensitive (all drivers with actions)

ASCOM treats `SelectWheel`, `selectwheel` and `SELECTWHEEL` as the same action: the
`ActionName` parameter of `Action()` is case-insensitive, and the names in
`SupportedActions` may use any casing. Match the requested name against the supported
list without regard to case, in `action()` and in `can_action()` alike, and throw
`ActionNotImplemented` only when no supported name matches. The drivers with
actions already do this: the Player One camera (`to_lower_copy`), the Celestron
focuser (`same_action`), the iOptron and Celestron mounts' `gps_status`
(`util::is_gps_status_action`) and the ZWO EAF, ToupTek AAF and iOptron iEAF
focusers' `SetZero` (`util::same_action_name`, `alpacacore/util/action_name.h`).
A new driver with actions does the same.

### The not-implemented answers are `AlpacaDriver`'s defaults (all drivers)

`AlpacaDriver` (`alpacadriver.h`) defines `get_supported_actions()` (empty), `can_action()` (false),
`action()` (`ActionNotImplemented` naming the action) and the three `command_*` (`MethodNotImplemented`,
0x400) inline, issue #1757. A driver overrides one of them only to give it real behaviour (a vendor action, a
`Command*` pass-through to its protocol), never to restate the default: a copied override was how the
message and the error spelling drifted across 40 files.

### Camera ROI alignment (all camera vendors)

Every camera SDK constrains ROI geometry, and the pattern is the same everywhere:
**keep the client-requested values for the Alpaca interface, align down for the SDK
call, and pad outputs if needed** — ConformU's read-back checks must see the requested
geometry. Per-SDK constraints (the only vendor-specific part): ZWO width%8 / height%2
after binning; SVBONY width%8 / height%2; Player One width%4 / height%2; ToupTek even
sensor-resolution width/height/offset AND an even binned output size (see the ToupTek
odd-bin-factor note for the 3×3 subtlety and the #977 odd-NumX rule).

### Camera frame layout (ZWO, SVBONY, Player One, ToupTek and Altair, QHY, iGuider)

A camera driver builds its `ImageArray` through `util::build_frame_image`
(`AlpacaCore/include/alpacacore/util/frame_layout.h`): it describes the SDK buffer
(format, stride, source size), the window (crop offset, output size) and the edge
rule (`ZeroFill`, or `ReplicateOne` for the #977 one-pixel deficit), and passes its
vendor name for the refusal text. Never copy pixels, swap BGR or read 16-bit samples
in a driver; the module refuses a short buffer and validates the result. The iGuider passes the complete
V4L2 luma plane and its validated subframe. gPhoto builds its own image, and the remotealpaca
camera decodes the upstream's ImageBytes reply in its
client (`RemoteAlpacaClient::get_image_array()`).

### Camera argument order (all camera vendors)

A camera member refuses in one order on every brand (#2259), so a client writes one error handler:

- **`StartExposure(duration, light)`**: (1) a NaN, negative or infinite duration, or one too large to convert to
  microseconds, is `InvalidValue` (a static cap such as GPhoto's 3600 s belongs here too); (2) `NotConnected`; (3) a
  duration below `ExposureMin`, 0 included, runs at `ExposureMin`, and one above `ExposureMax` is `InvalidValue`; (4) a
  frame (NumX, NumY, StartX, StartY, bin) that does not fit the sensor is `InvalidValue`; (5) an exposure running or
  starting is `InvalidOperation`.
- **`BinX`, `BinY`, `NumX`, `NumY`, `StartX`, `StartY` setters**: (1) a bin, NumX or NumY of 0 or less, or a StartX or
  StartY below 0, is `InvalidValue`; (2) `NotConnected`; (3) a bin the camera does not support is `InvalidValue`; (4) an
  exposure running or starting is `InvalidOperation`. The setters do not check the sensor size: StartExposure does
  (ConformU sets a NumX beyond the sensor and expects StartExposure to refuse it).
- **`SetCCDTemperature(temperature)`** (#2487): (1) a NaN or infinite setpoint, or one outside a static bound, is
  `InvalidValue`; (2) `NotConnected`; (3) a range only the connected device knows is `InvalidValue`; never clamp. A
  range is enforced only where the SDK or device reports it: Player One `caps_.target_temp_min/max` and the ZWO and
  SVBONY control caps (`MinValue`/`MaxValue` of the target-temperature control) at step 3, QHY's static bounds
  (above -273.15, at most 60) at step 1. Never invent a number for a camera that reports none. A camera with no
  cooler (GPhoto, the iGuider) does not implement the member.

The contract sweep probes these disconnected, connected and while an exposure runs (started through each camera's
tier-3 recipe). `kProbeExemptions` in `test_contract_sweep.cpp` lists each camera that still drifts, and
`kExposingRefusalExemptions` each camera that takes a good write or a second StartExposure while exposing; the fix
deletes its rows.

The value checks of that order live in one module, `util/camera_frame_request.h` (#2261): `check_exposure_duration`
(StartExposure step 1), `exposure_microseconds` (step 3), `check_frame_on_sensor` (step 4; `frame_sensor_misfit` is
the same check as a value, for a driver that answers one text or only skips an SDK write, as ZWO does), and for the
setters `check_bin`, `check_frame_size` and `check_frame_start` (step 1) and `check_bin_supported` (step 3), and for
SetCCDTemperature `check_ccd_setpoint` (step 1; the cooled drivers ZWO, SVBONY, Player One with iCAM, ToupTek with
Altair and QHY call it, QHY with its static `CcdSetpointBounds`). A camera driver calls them at those points and never writes its own copy. It supplies the connection and exposing checks, the
device lookups (ExposureMin and ExposureMax, the supported bins, the sensor size at the current bin) and its own
InvalidValue texts (`CameraRequestTexts`; the codes are the same on every camera). Only the SDK alignment above and
vendor limits (GPhoto's 3600 s cap and nearest shutter speed, the iGuider exposure steps) stay in the driver. Every
camera driver calls it: ZWO, SVBONY, Player One (with iCAM), ToupTek (with Altair), QHY, GPhoto and the iGuider. Three
keep a check for a vendor reason, named at the call: QHY and GPhoto their ExposureMax check in seconds (QHY's range
may be unreported, GPhoto maps a duration to a shutter speed) and QHY its per-bin SDK query; the iGuider its subframe
value checks, whose text names the value.

### Camera PercentCompleted and cooler members (all camera vendors)

- **AlpacaBridge supports `PercentCompleted` only while `CameraState` is `Exposing`.** ICameraV4 optionally permits
  Waiting, Reading and Downloading too, and requires `InvalidOperation` in every other state. The project's
  exposing-only policy lives once, in `CameraDriver::get_percent_completed_checked()`;
  the GET route and the DeviceState builder both call it, never the virtual `get_percent_completed()` (the raw
  driver value, 0..100). It reads `CameraState` and the raw value first, so a link fault or `NotConnected` still
  surfaces before the `InvalidOperation` (ADR 0006, 0009). That `InvalidOperation` is the contract's answer, thrown with
  `AlpacaException::asked_too_early()`, so the router logs it at DEBUG (#3570). DeviceState therefore omits `PercentCompleted` while the
  camera is not Exposing, on purpose, and carries it as an integer while Exposing. A new camera driver adds
  nothing for this; it only keeps `get_percent_completed()` honest while Exposing.
- **`CoolerOn` (get and set) and `CoolerPower` raise `PropertyNotImplemented` on a camera without a cooler**
  (ICameraV4: "if not supported"), gated on the capability the driver already uses (ZWO and SVBONY: the SDK
  control, Player One and QHY: the camera's cooler flag, GPhoto: none). Never answer `false` or `0.0` for a
  member the camera does not have. With the cooler, `CoolerPower` is `0` when `CoolerOn` is false.
- **An SDK failure reading `CoolerPower` is the driver's normal error, never `0.0`.**

### Camera LastExposureDuration and LastExposureStartTime (all camera vendors)

- **Both raise `InvalidOperation` until an image has been successfully acquired** (ICameraV4: "if no image has yet
  been successfully acquired"), never `ValueNotSet`. A failed exposure publishes nothing and never erases the
  values of an earlier success; only a new success replaces them. Keep the exposure in flight in pending fields
  (`PercentCompleted` reads them) and publish under the state lock when the image is acquired
  (`util::LastExposure`, `util/last_exposure.h`, for supported pairs); clear them on disconnect. While disconnected both raise `NotConnected` first
  (`ensure_connected()`); a GPhoto abort during the decode leaves the body stopped, and it publishes nothing.
- In cameras that hold the state lock across initialization, fast-fail disconnected reads before taking that
  lock, then recheck connection under it. The first check avoids waiting behind connect I/O; the second closes
  the disconnect race. iGuider's connect I/O already runs outside its leaf state lock.
- **The duration is the actual one** (ICameraV4: "may differ from the requested duration"): report the applied
  register or shutter value after rounding/clamping, or monotonic shutter-open elapsed time for a driver-timed
  exposure. Configuration, mirror settling, readout, download and decode do not count as integration.
- **The start time is when the camera started to collect photons**, not the `StartExposure` request. Capture
  candidate UTC at the acquisition boundary after deferred configuration, and refresh it for a retried attempt;
  use `TaskClock` for elapsed time and progress, never as UTC. Host SDK-call timestamps still need rig evidence
  for sensor-start accuracy. If no trustworthy source exists, the optional property may raise
  `PropertyNotImplemented` rather than invent a timestamp; document that vendor's limitation.

### A geometry write keeps the last image (all camera vendors)

- `Bin*`, `Num*` and `Start*` are the **next** exposure's frame. After an exposure, a write to one leaves `ImageReady`
  true and `ImageArray` and `LastExposure*` as they were, at the dimensions the image was taken with, until the next
  `StartExposure` (issue #3839). A client may set up its next frame before it downloads this one. A driver never calls
  `util::CaptureSession::discard_image()` from a geometry setter, and an `ImageArray` carries its own dimensions, never
  the current `NumX`/`NumY`. A proxied camera follows its upstream. A geometry write while an exposure runs is still refused.
  Checked by: the contract sweep's "a geometry write keeps the last image" case, on every camera host.

### Camera values the SDK cannot give (all camera vendors)

- **`ElectronsPerADU` and `FullWellCapacity` raise `PropertyNotImplemented` when the SDK has no figure that follows the
  current gain and mode** (ICameraV4: "if not available"); never `1.0`, `0.0`, the ADU saturation (MaxADU) or a static
  figure. Once connected they raise it (`NotConnected` first while disconnected). Today: QHY, ToupTek (and Altair),
  SVBONY, GPhoto, the iGuider and ZWO (the SDK's `ElecPerADU` is one static number) raise it for both; Player One raises it for
  `FullWellCapacity` and returns the real per-gain `POA_EGAIN` for `ElectronsPerADU`, raising it only when the camera
  lacks `POA_EGAIN` or the read fails. A client such as Ara stores whatever it is told, so a missing value beats a false
  one. Restore a return only when a per-gain source turns up.
- **`SensorName` is never a placeholder**: ICameraV4 makes it mandatory and says to "return an empty string if the name
  is not known". It never raises PropertyNotImplemented, and a literal such as `"<vendor> Sensor"` is a made-up
  name. The camera model is not a sensor name either, and clients write the value to FITS: return `""` unless the SDK
  names the sensor part, as Player One's does (issue #3911). Checked by: the contract sweep's "SensorName is not the
  camera model" case, on every camera host.
- **Every ICameraV4 property that describes the sensor, the frame or the readout modes raises `NotConnected` while
  disconnected** (#4019), also when the value is a constant or was read before the Connect, during a Connect and after
  a lost link: `SensorName`, `SensorType`, `CameraXSize`/`YSize`, `PixelSizeX`/`Y`, `MaxADU`, `HasShutter`,
  `ExposureResolution`, `BinX`/`Y`, `MaxBinX`/`Y`, `NumX`/`Y`, `StartX`/`Y`, `ReadoutMode`, `ReadoutModes`. A driver
  that keeps such a value under `mutex_` checks before the lock and again under it. A write of the only valid value
  (`ReadoutMode` 0, `BinX`/`BinY` 1) is refused too, never dropped with success. The `Can*` capabilities are the
  exception: they answer connected or not. Checked by: the tier 2 sweep's "sensor and frame reads need a connection"
  case, on every camera host, with the list in `camera_disconnected_reads.h`.

### Mount `gps_status` action (iOptron, Celestron)

`Action("gps_status")` returns the JSON string `{"fix":<bool>,"latitude":<deg|null>,"longitude":<deg|null>,
"elevation":<m|null>}` so a client can tell that the site came from the mount's own GPS receiver, not from the bridge
config. `latitude` and `longitude` are the receiver's reading and are `null` unless `fix` is true; `elevation` is `null`
where the mount does not report one (iOptron and Celestron never do). It is listed in `SupportedActions` only while
connected, and on Celestron only when the bus probe found the GPS module; `NotConnected` otherwise. The format lives in
`util::format_gps_status` (`util/gps_status.h`); iOptron reads the `:GLS#` GPS digit and site, Celestron the AUX 0xB0
GPS module (see the vendor files). OnStep does not offer it yet.

### Telescope `findhomeissensorsearch` action (every telescope driver)

`Action("findhomeissensorsearch")` returns the JSON string `{"sensor_search":<bool>,"method":"<word>","model":"<model>"}`
so a client (Ara) can tell whether a completed FindHome puts the mount at its true home whatever position it believed
before. `sensor_search` is true only when FindHome is a search on the mount's own home or zero sensors; a slew to a
stored or power-on home is false, since a lost or wrong position lands it somewhere else. The action reads only state
the driver already holds (the connect's cache, or for OnStep the status frames this connection read), never the wire. It is listed in `SupportedActions` and `CanAction` is true only while connected;
`NotConnected` otherwise. The format and the method words live in `util/findhome_sensor_search.h`; `model` is the
mount model or code the answer depends on, else `""`. A client treats a missing action or a reply it cannot parse as
false, and even when true trusts AtHome only after a FindHome it sent in this session that ended with no error.

| Driver | `sensor_search` | `method` | Why |
| --- | --- | --- | --- |
| iOptron | true only for the HAE29C EQ (`0036`, `zero_search_active()`) | `zero_sensor_search` / `goto_stored_home` | The HAE29C runs the `:MSH#` zero sensor search (#2420); every other model's `:MH#` slews to the stored home. |
| Celestron NexStar | true only for a home-switch model (CGE Pro 13, CGX 23, CGX-L 24) whose RA and Dec home switch devices (AUX 0x30, 0x31) also answered at connect | `home_switch_search` / `no_home_sensor` | FindHome is `MC_LEVEL_START` on both axes, which drives each to its switch. The model is required too because a hand controller may answer the probe for a device that is not there (an AVX, for example). |
| Celestron CGX USB | true | `home_switch_search` | Connect refuses a CGX whose home switches do not answer. |
| Sky-Watcher direct | true when both axes report the home index feature (bit 0x04, the Wave) | `home_index_search` / `goto_stored_home` | AutoHome hunts the index sensors; other boards' FindHome is the count-frame goto to the power-on index. |
| Bisque / TheSkyX | false | `external_find_home` | TheSkyX's Find Home on a Paramount is likely a homing-sensor search, but the driver cannot tell which mount TheSkyX drives and no Paramount run has verified it. |
| OnStep | true once a status frame this connection read shows a home search (`h`, or `g` in a watched FindHome, with no GOTO; not a tangent-arm or sector-gear centring); a relink clears it | `home_switch_search` / `goto_stored_home` | The driver cannot read whether OnStepX has home sensors; `:hC#` slews to the stored home unless the frames show a switch search. |
| ZWO AM | false | `goto_stored_home` | `:hC#` slews to the stored home. |
| SynScan | false | `not_supported` | The handset has no home command (CanFindHome false). |
| Rainbow Astro | true for the RST series and the MC700GEII | `home_switch_search` / `not_supported` | `:Ch#` runs the controller's home sensor search, ended by its `CH` report; the configured model decides, and the other MC models have no home sensor (CanFindHome false). Fake evidence only. |

Tests: the `[findhome-sensor]` cases, one per driver.

### Telescope `motionsafety` action (every native telescope driver)

`Action("motionsafety")` returns the JSON string
`{"version":1,"refusal_reaim":false,"raw_motion_filter":<bool>,"pier_side_source":"ha_model|mechanical","driver_limits":<bool>}`,
exactly those keys in that order (#2819, the AB-12 shape both clients froze), so Ara and the guider can tell which
motion guarantees the driver keeps. Both refuse automated polar alignment on an AlpacaBridge telescope (DriverInfo
starts with `AlpacaCore `) that does not list it. The action reads only state the driver already holds, never the wire,
and logs nothing ([decision 0016](../../docs/decisions/0016-getters-never-wait-on-device-io.md), [decision
0007](../../docs/decisions/0007-lan-surface-threat-model.md)). It is listed in `SupportedActions` and `CanAction` is
true only while connected, with the driver's `findhomeissensorsearch` connection test; `NotConnected` otherwise. The
format lives in `util/motion_safety.h`. A new field bumps `version`.

- `refusal_reaim`: false everywhere. A refused slew is reported, never re-sent at another target (iOptron since #2510,
  see [the failure record](../../docs/failures/0017-ioptron-refused-goto-counterweight-up.md)). SynScan repeats a GoTo
  once on the #1105 miss shape (the mount covered 3/4 or more of the way, `kRepeatMissFraction` and `kFarMissRepeatCapArcsec`
  in `synscan_telescope_driver.cpp`, #2763); a refusal, with no travel, is never repeated, but a handset limit stop in the last quarter of a
  long slew that lands within 600″ Dec and 1° RA of the target still gets the one repeat, and the handset's real limit
  behaviour has not been captured.
- `raw_motion_filter`: `!allow_raw_motion_commands()` on the six drivers with the `allowRawMotionCommands` override
  (above); always true on Bisque and Celestron CGX, which refuse every `Command*`.
- `pier_side_source`: `mechanical` only where the driver derives SideOfPier from the axis positions it reads itself;
  `ha_model` otherwise, including a pier side the mount firmware or TheSkyX reports, since `ha_model` never overclaims.
- `driver_limits`: true only when an altitude and a meridian limit hold on every slew and the driver can rely on them.

| Driver | `raw_motion_filter` | `pier_side_source` | `driver_limits` | Why |
| --- | --- | --- | --- | --- |
| iOptron | override | `ha_model` | true | HA model with a site (the `:GEP#` digit is not read yet); the firmware's altitude limit holds on GoTo and tracking. |
| ZWO AM | override | `ha_model` | false | HA model with a site; GoTo enforces the firmware horizon and height limits. On a bare AM5, both a same-side GoTo and a westward MoveAxis crossed the configured −5° meridian limit ([#2943 rig evidence](https://github.com/open-astro/AlpacaBridge/issues/2943#issuecomment-7299505241)). |
| OnStep | override | `ha_model` | true | OnStepX GEM reports its own `:GU#` side letter, else the HA model; the firmware's horizon and meridian limits. |
| Sky-Watcher direct | override | `mechanical` | true only with both #436 limits set | SideOfPier from the Dec axis position the board reports (`k` is +1 on a board with no measured Dec sense). The board has no limits; the driver's are off by default, and one alone is false. |
| Celestron NexStar | override | `ha_model` | false | SideOfPier uses the handset's `p` reply. The driver checks altitude for CGX/CGX-L cross-pier handset GoTos only (#3231). The handset applies its own limits. Forced motor flips are refused (#2767). |
| Celestron CGX (USB and Wi-Fi) | true | `mechanical` | false | SideOfPier from the Dec encoder counts; no altitude or meridian limit, only the travel guard. |
| SynScan | override | `ha_model` | false | The handset's pointing state; its limits are neither read nor verified. |
| Bisque / TheSkyX | true | `ha_model` | false | TheSkyX's `DoCommand(11)`; TheSkyX's slew limits are not read. |
| Rainbow Astro | true | `mechanical`, else `ha_model` | false | No `Command*` pass-through. `mechanical` while SideOfPier comes from the Dec axis angle `:CY#` less the `:CG3#` offset; `ha_model` while it is the side the driver last read or predicted from the hour angle (no `:CY#`/`:CG3#` reading: an MC model that never answers, a failed re-read) or unknown, read from the held state with no I/O. The controller's limits are neither read nor verified. Fake evidence only. |

The remotealpaca proxied telescope does not list it: its pier side and limits are the upstream server's, so the clients
refuse automated polar alignment through it (fail closed). Tests: the `motionsafety` `[goto-safety]` cases, one or more
per driver, and the remotealpaca not-listed case.

### Telescope `moveaxislease` action (every telescope driver)

A MoveAxis runs until it is stopped (ASCOM), so a client that jogs the mount and then dies leaves the axis moving.
`Action("moveaxislease", "<seconds>")` lets a client opt in to a per-client lease (#2771): while it is set, each
`MoveAxis(axis, rate != 0)` that client sends must be sent again within the lease, or AlpacaBridge stops that axis with
the driver's own `move_axis(axis, 0)`, one ERROR line naming the device, axis and client. The rules:

- **Router level, every telescope driver.** The router serves the action before the driver's `action()` and appends
  `moveaxislease` to `SupportedActions` while the telescope is connected; no driver lists or implements it. The book is
  `util::MoveAxisLeaseBook` (`util/move_axis_lease.h`), one per telescope in the `TelescopeDriver` base
  (`move_axis_leases()`), clock-free and I/O-free under its own leaf mutex, never held across a driver call.
- **The value.** An integer 1 to 30 (bare, or a JSON string; a JSON-body value arrives with its quotes) sets the
  caller's lease and answers it; `0` clears it; `""`, `"{}"` (no Parameters) or an empty JSON string reads it
  (`"0"` when none). Anything else is `InvalidValue`, before the connection check; a set or a read while disconnected is
  `NotConnected`. The name matches case-insensitively. A telescope holds at most 256 leases; a full
  book drops those of clients the Connected registry no longer holds. The web UI's own requests
  (`X-AlpacaBridge-Client: web-ui`) never hold one.
- **The client.** The key is the Connected registry's address + ClientID (`extract_client_key`, `router_helpers.h`).
  Only a MoveAxis from that key renews a lease; another client's requests, its polling included, do not. A MoveAxis
  from a client with no lease takes the axis over and drops its entry. A client's `Connected=false` or Disconnect drops
  its lease; the last client out drops them all. Only a key the Connected registry holds (`Connected=true` or
  `Connect` from that address and ClientID) sets a lease; a set from any other key is `InvalidOperation` and sets
  nothing, so one host cycling ClientIDs cannot fill the book (#2857). Reading and clearing need no registration.
- **What ends it.** `MoveAxis(axis, 0)` drops that axis's entry. AbortSlew, Park, FindHome, every slew route and a
  disconnected telescope drop every entry, so an expiry never stops a GoTo that followed a leased MoveAxis; a MoveAxis
  still in the driver when one of those lands gets no lease afterwards (the book's generation), but still counts as
  running for the MoveAxis silence interval (#2855). The stops that no route sends end it too (#2856): a Connect to a
  telescope that reads disconnected or connecting (where a relink stop goes out) drops every entry; the silence
  watchdog's own stop drops every entry noted before the stop started, and a MoveAxis noted while the stop runs keeps
  its running flag and lease (#2922), but only when AbortSlew returned or every axis stop did: one axis stop alone
  proves nothing, because it is a no-op on an axis with no MoveAxis, so the entries stay for the retry (#3921). After an
  AbortSlew that threw the watchdog probes `Slewing` again on the next tick, with the interval that tripped, and repeats
  the stop while it reads true and the clients stay silent; a probe that throws sends no stop. And a driver's MoveAxis
  cap, where it clears its own jog flag under its state lock, drops that axis (`note_axis_stopped()`), so a later slew no
  route started gets the configured silence interval.
  So do, in the section that clears the jog flag, the stop of a refused cap start (NexStar, SynScan, iOptron, ZWO,
  OnStep, Sky-Watcher), the stop of a ZWO Sync and the NexStar `MoveAxis(axis, 0)` that stops both axes (#3905).
- **The timer.** The server's 1 s timer calls `TelescopeDriver::stop_expired_move_axis_leases()` for every telescope
  in `Router::run_motion_watchdogs()`, before and whatever the silence interval is: a lease runs with
  `motion_watchdog_seconds` 0. A stop that throws is logged; the 60 s MoveAxis cap and the silence watchdog stand behind it.
- **The MoveAxis silence interval.** Without a lease, the #547 client-silence watchdog uses the shorter of the
  configured interval and `kMoveAxisSilenceStopInterval` (10 s) while any axis runs under MoveAxis; a GoTo keeps the
  configured 30 s. Any client's request counts as activity. Evidence (#2771): ConformU sends no request for
  `MOVE_AXIS_TIME` (2 s) while an axis moves; the longest gap between report lines while an axis moves is 3.22 s on
  the Fake reports and 4.92 s on a rig (Wave 100i Wi-Fi), and 9.43 s anywhere in the MoveAxis block (AM5 Wi-Fi, the
  tracking-retained pass, two 2 s moves); N.I.N.A.'s `DevicePollingInterval` defaults to 2 s. The numbers and sources
  are in the constant's comment.

Tests: the `[move-axis-lease]` cases (`test_move_axis_lease.cpp`, `test_telescope_driver_watchdog.cpp`) and the
`moveaxislease` cases in `AlpacaHTTP/tests/test_routing_requests_and_telescope_motion.cpp`.

### Camera-attached thermal switches pick their camera (ZWO, ToupTek, Player One)

A Switch that drives a camera's dew heater or fan (ZWO Dew Heater, ToupTek thermal,
Player One thermal) binds through `util::choose_thermal_camera()`
(`alpacacore/util/thermal_camera_choice.h`), never a bare position in the
enumeration. A bare index bound the 5.0.0~beta4 rig's dew heater to an ASI290MM Mini
(no heater) at index 0 beside the ASI2600MM Pro at index 1, and the refusal named
neither camera. The rules:

- **`cameraIndex` -1 is Auto**: the one attached camera with the controls; none or
  several is a refusal that lists them. A `serialNumber` (ZWO, Player One, ToupTek) binds that
  camera only and never falls back to the index. A pinned index binds that camera
  whatever the listing says, so the driver's own probe decides (the ToupTek tail light
  has no flag), and an empty probe throws `util::thermal_capability_refusal()`, which
  names the camera to pick. Saved switches keep their index.
- **One listing per vendor**, `list_<vendor>_*_cameras()`, used by the driver's connect
  AND by `GET /management/v1/thermalcameras`, through
  `DeviceCatalog::add_thermal_camera_lister()` so the router includes no vendor header
  for it. A listing that must open cameras (ZWO controls and serial, Player One
  heater/fan) opens through the vendor's ref-counted wrapper and closes again.
- **The web form is the `createThermalCameraPicker()` dropdown** (model in `format.js`,
  `thermalCameraOptions`) and it always asks: nothing is preselected for a new switch,
  cameras without the controls are disabled, the submit refuses until one is picked,
  and Auto is not offered (a rig can carry a 2600MC, a 6200 and a 2400, all with
  heaters, and a guess that follows a camera swap is the bug this replaced). Its select
  has no `name`, so it never reaches `FormData`; the submit reads `picker.read()`. A new
  camera-attached switch for another vendor reuses all three pieces.
- When `CanWrite(id)` is false, `SetSwitch` and `SetSwitchValue` raise `NotImplemented`
  (0x400) after the id, finite value and connection checks (#4181).

### FilterWheel semantics (all vendors)

- **`Position == -1` IS the ASCOM "moving" sentinel.** SDKs that report `-1` while in
  motion (ToupTek AFW) or a distinct moving state (Player One `PW_ERROR_IS_MOVING`)
  map directly onto it — pass it through; don't invent a separate is-moving flag, and
  never translate the SDK's moving-read into an exception on the read path.
- **A driver that waits for its own commanded target bounds the wait** (issue #3469): once the
  driver has sent a move and holds `-1` until the wheel reports that slot, a move that has not
  reported it within a deadline has failed, whether the wheel meanwhile answers another slot or
  `-1`. `Position` then throws `DriverException` naming the target and what the wheel reports,
  and keeps throwing until the next move or a reconnect, never `-1` (the async rule); `DeviceState`
  omits `Position`; `Connected` and the link fault are untouched, as every read was answered.
  Size the deadline from the slowest rig move: 30 s for the WandererAstro SFW (19.1 s homing
  move), the iOptron iEFW (3.5 s) and the ZWO EFW (4.5 s, #3920). A wheel the driver keeps no
  target for (Player One, ToupTek AFW) is passed through as above. The QHY integrated CFW also bounds a `-1` with
  no move pending, because its `-1` can be a failed read (#3922). Known exception: the QHY integrated CFW ends a
  move that rests 2 s on another slot by reporting that slot, with a WARN (issue #777).
- **Names must be non-empty** — default `"Filter 1..N"`; names and focus offsets are
  settable while disconnected.
- **Slot data lives in `util::FilterWheelSlots`** (`filterwheel_slots.h`, issue #1991): the
  slot count is known from a successful connect until the next Disconnect (WandererAstro:
  always, its lineup is 8-slot). While it is known, names and offsets must have one entry per
  slot and a lone shorthand token expands; while it is not, they are taken as given and
  resized, with a warning, at the next connect. A lost link keeps the count until the Disconnect.
- **DeviceState includes operational fields only** (e.g. `Position`); omit `Connected`
  for ConformU compatibility.

### Rotator Reverse and MechanicalPosition (all rotator drivers)

With Reverse on, the native drivers report `MechanicalPosition` in one of two ways. The owner decided on
2026-12-24 to keep both (issue #3922). Do not change a driver from one to the other. Without Reverse and without
a Sync, `Position` equals `MechanicalPosition` on each of them.

| Driver | `MechanicalPosition` with Reverse on | `Position` with Reverse on and no Sync | Reverse is applied by |
| --- | --- | --- | --- |
| ZWO CAA | the physical angle; Reverse does not change it | 360 - `MechanicalPosition` | the SDK |
| iOptron iFR | the physical angle; Reverse does not change it | 360 - `MechanicalPosition` | the firmware |
| WandererAstro | the mirrored angle | equal to `MechanicalPosition` | the driver |
| PrimaLuceLab ARCO | the mirrored angle | equal to `MechanicalPosition` | the driver |
| Pegasus Astro Falcon v2 | the mirrored angle | equal to `MechanicalPosition` | the driver |
| OnStep | the mirrored angle | equal to `MechanicalPosition` | the driver |
| remotealpaca | the value of the upstream server | the value of the upstream server | the upstream server |

- The mirrored angle is 360 - the angle without Reverse, wrapped into 0-360.
- `MoveMechanical` uses the same frame as `MechanicalPosition`. With Reverse on, the same `MoveMechanical` angle
  thus turns a ZWO CAA or an iFR to a different physical angle than a rotator that mirrors.
- ASCOM says that `Position` equals `MechanicalPosition` until the first Sync. With Reverse on, ZWO CAA and iFR
  do not agree with that text. This is the accepted difference, not a defect to correct.
- WandererAstro and Pegasus Astro mirror relative to the unit's own reverse flag. A unit whose flag is on reads `Reverse` true
  and its angle is not mirrored; there, Reverse off gives the mirrored angle.
- A new rotator driver adds its row to this table.

### GPIO power-switch / soft-PWM drivers (general rules)

All GPIO 12V power-port Switch drivers (ZWO ASIAIR Pro / Plus CM4 / Plus RK3568,
ToupTek StellaVita, iOptron iMate, and any future board) share these rules; the vendor
notes carry only the pin map and per-board deltas.

- **One driver for every board above** (issue #2264):
  `util::PowerPortSwitchDriver<Wrapper>` (`alpacacore/util/power_port_switch_driver.h`) holds
  the connect and disconnect gates, the power-on state, the value checks and the error order,
  so a fix to the rules below lands there once. Each vendor's factory builds a plain-data
  board profile (strings, per-port metadata, the power-on state) and passes the constructor
  arguments of its port wrapper, `util::OwnedSoftPwmPorts<Backend>` below. A future board adds a
  profile and a backend, not a driver.
- **One engine for the port table, the values and the PWM workers**
  ([decision 0027](../../docs/decisions/0027-gpio-soft-pwm-composition.md)):
  `util::SoftPwmPorts` (`alpacacore/util/soft_pwm_ports.h`) is held as a member, never a base
  class, and talks to the kernel only through a `util::GpioLineBackend` (`gpio_line_backend.h`):
  `util::GpiodLineBackend` (libgpiod v2) or the vendor's own (`PwmGpioMiscBackend`, the ASIAIR
  Plus RK3568 ioctl path, with its two ioctl numberings and its kernel index offset). The wrapper
  type is `util::OwnedSoftPwmPorts<Backend>`. The ASIAIR Pro, Plus CM4 and Plus RK3568, the iOptron iMate and the ToupTek
  StellaVita are on it (the roster is `docs/adoption/0027-gpio-soft-pwm-composition.md`). The Sky-Watcher SynLink
  is the one board whose heaters are kernel PWM channels: it uses the same driver over its own sysfs port wrapper and
  has no PWM thread (decision 0027 rule 10), and its read-only sensor switches carry a `PowerPortReadingRange`;
  none has a wrapper of its own, and a factory's test overload takes a `util::GpioLineBackend` and a
  `util::TaskClock` in place of libgpiod and the wall clock. A test drives the engine over `FakeGpioLineBackend` and `FakeTaskClock`
  (`tests/test_soft_pwm_ports.cpp`), with no real sleep.
- **libgpiod v2 only** (`libgpiod-dev (>= 2.0)`, `libgpiod3` runtime): one
  `gpiod_line_request*` owns all lines together; values go through
  `gpiod_line_request_set_value`. Never port back to the v1 per-line API. The daemon
  user needs `gpio`-group access to the chip/char device via a udev rule.
- **A connect reads the ports and changes none** (issue #300): these boards drive
  the DC ports high at boot (`gpio=...=op,dh[,pu]`), but a user may have changed
  that or a previous session left a port off. A libgpiod wrapper claims its lines
  through `util::claim_outputs_at_current_level()` (request as-is, read, reconfigure
  to outputs at the read levels) and its cache follows the line through
  `util::reconcile_cached_value()`; never request a line with an initial value. The
  RK3568 on ZWO's stock `pwm_gpio.ko` cannot read its pads (`GET_LEVEL` lies), so it
  keeps its "on" cache; on `pwm_gpio_compat` (the OpenAstro image) `GET_LEVEL` reads the
  pad, and it reads its ports like a libgpiod board (#3567).
- **Power-on state is applied once per server start, never at connect**
  ([decision 0021](../../docs/decisions/0021-power-port-power-on-state.md)):
  `powerOnState` = `leave` (default) / `restore` / `off`, applied by
  `apply_power_on_state()` from the router's start; `off` only on the first start of a
  boot. Every successful write saves through `util::PowerPortStateStore`. `write_mutex_`
  is held over the port write and its save, so of two concurrent writes the last one on the port is the one
  reported and saved, and a client's write checks the connection again under it (#3922). Lines a start
  drove stay claimed with `Connected` false; a driver's `get_connected()` is its own
  flag, never the wrapper's `is_open()`. A new GPIO power-port driver implements all of it.
- **Never power-cycle on disconnect**: `close()` releases the lines without driving a
  boolean line low; a PWM port first stops its worker and drives a defined steady
  level (duty > 0 ⇒ high); a port the worker never drove is left alone. Users who want a port off must set it off in the client
  before disconnecting. Do NOT add a drive-low-on-close path without making it opt-in
  config — it would silently flip the policy for everyone who upgrades. Documented
  user-facing in [`AlpacaCore/PowerPorts.md`](../../AlpacaCore/PowerPorts.md).
- **Userspace soft-PWM, per-port worker threads** (a bit-bang on absolute edges): hardware
  or DMA PWM is board-specific and unavailable/unreachable on every board we ship, so
  userspace toggling is the standard mechanism. `util::SoftPwmPorts` computes each edge as a
  deadline from the period's start and waits for it on the `TaskClock`
  ([decision 0005](../../docs/decisions/0005-task-clock.md)), so a write's latency does not drift
  the duty and a test drives the edges with `FakeTaskClock`; the iMate and StellaVita wrappers
  still use `sleep_for` until they move onto it. Steady-state 0%/100% skips the
  per-period syscall. Every line write checks the return code — on failure, log at
  ERROR and set the per-port stop flag so the thread exits cleanly instead of looping
  while the ASCOM API reports success (the engine does it for every backend, and `set_value` on
  the stopped port answers `DriverException` until the next open). Two-phase shutdown: signal stop under the
  mutex, join outside it, settle and release under the I/O lock (the classic
  join-under-the-same-mutex deadlock otherwise).
  These per-port periodic workers are not operation-slot bodies; a cancellable one-shot
  or polling body added to a GPIO driver uses the slot (Threads & shutdown in [driver-lifecycle](driver-lifecycle.instructions.md)).
- **PWM frequency is the lever, not load type** — a flat panel's internal LED driver
  smooths a too-fast chop into plain on/off (a panel that "won't dim" at 1 kHz dims
  fine at 50 Hz); resistive dew heaters dim at any frequency; regulated gear
  (cameras/mounts) stays on/off regardless. The default is **per-driver**, verified
  against the stock firmware's actual value or on real hardware — never re-derived
  from bench psychoacoustics: ASIAIR Pro/CM4 1 kHz, ASIAIR Plus RK3568 50 Hz, iMate
  50 Hz, StellaVita 100 Hz.
- **`SetSwitchValue` checks the id, a finite value and the port's range before the
  connection** (issue #2264): Min/MaxSwitchValue are static on these boards, so a
  non-finite or out-of-range value answers `InvalidValue` while disconnected, and a valid
  one `NotConnected`. The order is id, finite value, range, connection, writability.
  Tests: the "value range is InvalidValue while disconnected" case of each board.
  The same order holds for every switch whose range is static (Wanderer Box, Gemini PDH, SV241, SynLink, Celestron
  dew heater, Jackery). Where the camera gives the range (ZWO, Player One and ToupTek thermal switches), and for a
  Gemini DEW output's range in its present mode, only the finite check and the widest range come first.
- **A write and the record of what was written are one step** under a write mutex that no getter takes: of two
  concurrent `SetSwitchValue` calls the last one on the wire must also be the one reported and saved
  (`write_mutex_` in `PowerPortSwitchDriver::set_switch_value()`, the Wanderer Box and the Gemini PDH, issue #3922).
- **`GetSwitch` is `value > MinSwitchValue`**, never `value > 0`: ASCOM returns False only at the minimum, so a sensor
  at -5 degC with a minimum of -11 reads True.
- **Read-only pass-through ports** (e.g. iMate DC3): a write with a valid value checks the
  connection first (a disconnected write answers `NotConnected`), then throws
  `NotImplemented`; the capability is unit-tested on a connected fake.

### Platform 7 InterfaceVersion + DeviceState

- Drivers advertise ASCOM Platform 7 interface versions: Camera 4 (ICameraV4),
  Telescope 4, Focuser 4, Rotator 4, FilterWheel 3, Switch 3, CoverCalibrator 2 (ICoverCalibratorV2),
  ObservingConditions 2.
  Keep `get_interface_version()` and its unit-test assertion in sync when adding a driver.
- **Do not** write a per-vendor `get_device_state()`. Each device base class
  (`CameraDriver`, `TelescopeDriver`, …) implements it once, inline, building the
  operational-property list by calling that device's own property getters inside a
  `try { … } catch (const std::exception&) {}` (a getter that throws — `AlpacaException`
  or any unwrapped vendor error — is omitted, never propagated) and
  appending a `TimeStamp` via the inline `device_state_timestamp()` helper only when at least
  one operational value is available. If every operational read fails, return the empty list
  with no `TimeStamp`, even while connected (the ASCOM read-all FAQ). A disconnected driver
  also returns the empty list (each base class checks `get_connected()` first). Using the
  same getters as the GET endpoints guarantees DeviceState ↔ GET consistency, which is
  what ConformU checks. A new vendor driver inherits the compliant DeviceState for free.
- DeviceState is **not an atomic snapshot**: each getter locks the driver mutex
  separately, so e.g. `RightAscension` and `Slewing` can straddle a state change, and a
  device dropping mid-call yields a partially populated response. The old per-vendor
  overrides read everything under one mutex. ASCOM doesn't require atomicity and
  ConformU only checks DeviceState ↔ GET consistency, so don't "fix" this by adding a
  snapshot lock — but don't build features that assume mutual consistency within one
  DeviceState response either.
- The base `get_device_state()` and `device_state_timestamp()` are **inline in the
  headers on purpose**: an out-of-line virtual would make the device class's vtable a
  "key function" emitted only in the core library, and the per-vendor static libraries
  (linked before it) would fail to resolve `vtable for XDriver`. Keep them inline.
- **Value types must match the ASCOM member type**: ConformU coerces each DeviceState
  value to the member's declared type and treats a failure as "property not included"
  (INFO, not an issue, so it hides in a passing log). `PercentCompleted` is a `short`; the
  camera base emitted it as a double (`0.0`) for a year and every camera log carried the
  INFO line. Emit integers for integer members (`CameraState`, `PercentCompleted`,
  `Position`, …) and doubles only for double members.
- ConformU is lenient about DeviceState contents (it does not require a fixed property
  set or even a TimeStamp — the iOptron switch passed at ISwitchV3 with neither), but it
  does flag values inconsistent with the individual GETs. The getter-based pattern above
  satisfies it. Still, bumping any InterfaceVersion **requires a fresh ConformU V4 run on
  real hardware** before release, since it switches ConformU to the stricter test suite.
