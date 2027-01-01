---
applyTo: "AlpacaCore/src/vendors/skywatcher/**,AlpacaCore/include/alpacacore/vendor/skywatcher/**,AlpacaCore/tests/*skywatcher*,AlpacaCore/conformu/Sky-Watcher/**"
---

### SkyWatcher (Wave / direct motor controller)

Related decisions and failures — read when changing the behavior they explain:

- [Pointing-clock decision](../../docs/decisions/0001-skywatcher-pointing-clock.md)
- [Connect-without-site decision](../../docs/decisions/0019-connect-without-site.md)
- [EQMOD board-detection failures](../../docs/failures/0006-eqmod-board-detection.md)
- [EQMOD pointing-validation failures](../../docs/failures/0007-eqmod-pointing-validation.md)
- [EQMOD cross-axis motion failures](../../docs/failures/0008-eqmod-cross-axis-motion.md)


Devices: Telescope. Vendor key `skywatcher` — distinct from `synscan`, which speaks the
hand-controller protocol. This driver speaks the **Sky-Watcher motor controller command
set** (the `:` command / `=`|`!` reply protocol) directly to the mount's motor board.
Target hardware: Wave 100i/150i (also applicable to AZ-GTi-class mounts).

Protocol documentation: `AlpacaCore/external/SynScan/SkyWatcher_Motor_Controller_Command_Set.md`
(shared with the SynScan vendor directory). No external SDK required.

Connection types: Serial (the mount's own USB port or an EQDIR-class adapter, 8N1; the scan probes
9600 then 115200 per port, because an EQ board's built-in PL2303 port answers only at 115200,
so a silent Prolific/FTDI/CH340-class port takes about 3.3 s to probe: 1.5 s at 9600, the
300 ms SynScan echo guard, 1.5 s at 115200, each read bounded by `poll(POLLIN)` against its
deadline so a port that ignores `VTIME` cannot stretch it; `util::scan_serial_ports()` probes the
ports concurrently, so several silent adapters do not add up; #403 records the measurement) and Network (built-in Wi-Fi module,
**UDP** port 11880 — one command per datagram, one reply per datagram; AP-mode address
192.168.4.1). The wrapper retransmits up to 3 times on UDP timeout and drains stale
datagrams before each send so replies cannot get off-by-one.

- **The serial probe asks for a SynScan handset echo first and skips the port if one answers** (`util/synscan_handset_probe.h`, 2026-09): a SynScan V4 hand controller (fw 04.40.00, built-in PL2303 `067b:23a3`) shares the Prolific adapter class this scan targets, and it stops answering serial ENTIRELY after receiving bytes at the wrong rate — one motor-controller probe at 115200 is enough — until it is power-cycled (unplugging the mount is not enough when the handset runs on USB power from the SBC). On the EQM-35 Pro rig this was the whole "hand-controller commands time out" report: the handset had been wedged by this probe at service start. The guard is at the top of `probe_skywatcher_port()`, gated on the caller's baud not being 9600 (the rate that is safe for a handset to receive). Since the EQ-class support landed, `kProbeBauds` includes 115200, so the guard fires on every scanned port that stays silent at 9600 and costs its 300 ms echo timeout there; it still covers every future non-9600 caller; the same hazard applies to any other scan that sends non-9600 traffic to Prolific-class ports (the iOptron iEAF/iAFS2/3 and iEFW handshakes at 115200 are the known ones — not yet guarded). The SynScan driver's serial connect additionally claims the port with `TIOCEXCL`, an independent layer that blocks a concurrent same-process open regardless of baud. Hardware-verified 2026-09-09 (EQM-35 Pro rig): the exact-echo path connects cleanly, a manual open of the port while connected fails with `EBUSY` and succeeds again immediately after disconnect (no lock leak), and an abrupt `systemctl restart` mid-poll still re-detects the handset on the very first probe after restart (the closest this rig can reproduce of the stale-reply race the tolerant read loop targets). **Not exercised by a hardware pass yet:** the baud gate firing at 115200 — the fix's own validation branch only ever called `probe_skywatcher_port()` at 9600; its trigger (`kProbeBauds` including 115200) is now on `main`, so the combined guard-plus-115200 path still needs its own hardware pass on the EQM-35 Pro rig. **Reverse direction (review on open-astro#242):** the guard sends the 9600 echo to a port that may be a Sky-Watcher motor board expecting 115200 — could a board be wedged by wrong-rate bytes the way the handset is? Empirically no, and the guard adds no new class of traffic: on `main` the probe has always sent `:e1` at 9600 to every candidate port, and `driver/skywatcher-eqm35`'s `kProbeBauds` tries 9600 first, so the real EQM-35 board received 9600 traffic before every successful 115200 detection during that branch's hardware bring-up (build a014531). The guard only runs on the non-9600 pass, i.e. after that same port has just been probed at 9600. Still, when the branches are combined, the combined pass should confirm both directions on the same rig: handset not wedged by the scan, board still detected at 115200 after the 9600 echo.
- **Coordinates are equinox of date, not J2000.** `EquatorialSystem` reports Topocentric and
  RA/Dec come from LST, so they are mean-equinox-of-date; plate solvers return J2000, and the
  two drift apart by ~50"/yr since 2000 (~22 arcmin in 2026, mostly RA). Alpaca clients read
  the flag and convert; a raw solver output held next to the driver's reported RA/Dec does not,
  and a `SyncToCoordinates` fed a J2000 position writes the whole offset into the mount.
  Precess before comparing or syncing, and rule this out before reading a ~20' goto error as
  a driver bug (open-astro#230, Wave 150i report).
- **All pointing math lives in the driver.** The MC protocol only counts steps: the driver
  owns RA/Dec <-> axis-angle conversion (CPR read at connect via `:a`, timer frequency
  `:b`, high-speed ratio `:g`), LST computation, pier-side selection, and tracking-rate
  step-period math (`T1 = TMR_Freq * 360 / rate / CPR`, times the high-speed ratio in
  fast mode). The mount stores **no site or time** — site lat/long/elevation come from
  the web UI config or the Alpaca setters. **Latitude and longitude are mandatory on this
  vendor** (#274): `configuredevice` rejects a skywatcher config without both. Since #1474
  ([decision 0019](../../docs/decisions/0019-connect-without-site.md)) `Connected = true`
  succeeds without them and `require_site_locked()` makes every member that reads the
  hemisphere or the longitude throw `InvalidOperation` until each has been set, by config
  or by its setter; the site getters throw `NotConnected` while disconnected, then `InvalidOperation` until their own value is set
  (SiteElevation included). `Park` and the no-indexer `FindHome` work without a site: they
  move by mechanical counts and never call it. Their gotos skip RA backlash compensation
  until the site is known (`dispatch_goto_locked()`), since the RA approach side reads
  the hemisphere. A new call site of `hemisphere_south_locked()` or
  `local_sidereal_hours()` (which reads the longitude) in a public member must call it. A config **already on disk** is
  registered anyway, with a WARN, and left for those refusals: a device dropped at startup never enters
  the registry, so `configureddevices` cannot list it and the web UI offers no way to edit
  the entry that is at fault. That asymmetry is the rule for any new validation in
  `register_device_from_config` — reject `ConfigSource::Api`, warn on `ConfigSource::Persisted`.
  Since #380 that rule was one helper pair in the router (`reject_invalid_config()`, which took
  the source and the reason, and `normalize_persisted_connection_type()`, which turned an
  unrecognised persisted `connectionType` into `"serial"`, never `"auto"`, so the connect fails on
  the port path instead of auto-probing and attaching to whatever mount answers). Every vendor is
  a device-catalog descriptor now and those helpers are gone: each descriptor's
  `Schema::normalize` applies the same source rule (reject `Source::Api`, warn on
  `Source::Persisted`), and the telescope schemas' `portPath`, `host` and `connectionType` checks
  do. The Sky-Watcher direct driver's descriptor
  (`AlpacaCore/src/vendors/skywatcher/skywatcher_schema.cpp`) is one; its factory
  (`skywatcher_catalog.cpp`) logs the missing-site WARN.
  Both coordinates are also **range-checked** (#398), inclusive of ±90/±180 since the poles and
  the antimeridian are real places, and rejecting NaN and the infinities: presence alone let a
  config carry latitude 200, which reads as northern to `hemisphere_south_locked()`, while the
  ASCOM setters have always refused exactly that at runtime — a validation a client cannot bypass
  but a config can is not a validation. The check was one shared
  `read_site_coordinates()` in the router, and is now each telescope schema's per-field range
  (the catalog's min/max for Sky-Watcher since #744, a normalize check for iOptron), and on the
  persisted path the offending coordinate is **cleared** so the driver's unset handling covers it. `0.0` is a real coordinate, so the driver tracks whether each
  was ever set rather than testing for the value — an unset southern rig would otherwise
  run northern pointing math: the #432 sky frame (both the `a1` term and dec), the RA
  tracking direction (#250, restored by #432) and the Dec rate / pulse-guide sign (#253).
  **Not #261**, despite what this line said before #432 and what the `#274` CHANGELOG entry
  still says as history: the pier-side label is picked from the sky hour angle and is
  hemisphere-independent, which is one of #432's findings; the mechanical branch is
  `k * side` and mirrors with the hemisphere only on a board with a measured sense (#458).
  Time comes from one function ([decision 0001](../../docs/decisions/0001-skywatcher-pointing-clock.md),
  #1472): `utc_now()` feeds the `UTCDate` readback and every LST computation (pointing,
  `SiderealTime`, pier side, gotos), so a client can explain `SiderealTime` from its own
  `UTCDate` and `SiteLongitude` reads. On a host the kernel reports NTP-disciplined
  (`detail::host_synchronized_probe()`, one `adjtimex` read) a `UTCDate` write throws
  `PropertyNotImplemented` and changes nothing. On an undisciplined host the write is accepted
  and its offset applies to all three; while it is armed the probe is re-sampled at most once
  per 30 s on the time path (#405), so the offset stops applying within about 30 s of the host
  becoming disciplined by slewing (INFO log; the flag only moves undisciplined to disciplined,
  since ignoring the offset is the safe side). Before #1472 the readback always honoured the
  write while a disciplined host's pointing ignored it. On an NTP-less host the router also steps the system clock from that write (#289). The
  offset is not sticky: it is dropped (with an INFO log) as soon as the host clock is stepped
  underneath it (Sync Time, NTP taking over, `date`), detected as the system and steady clocks
  disagreeing by more than 1 s since the write, and re-armed by the next `UTCDate` write; the
  30 s re-sample above covers discipline gained without a step. Tests pin both branches through
  the probe seam (`ProbeGuard` in `test_skywatcher_async.cpp`) rather than the build host's own
  clock state (#395). **This policy is Sky-Watcher-only.** A mount with its own clock (OnStep,
  Celestron, SynScan, iOptron, ZWO AM) has the ASCOM `UTCDate` setter write the MOUNT's time,
  and the driver's goto and sidereal logic then run on that clock (the mount itself may discard the write, as an aligned Celestron does), so those drivers keep aiming by the
  client's instant on purpose. They log the once-per-connection WARN when
  an NTP-disciplined host disagrees with the client by more than
  `HostClock::kClientDisagreementWarn`, through `alpacacore/util/client_utc_warning.h`
  (`ClientUtcWarning::warn_once()` after the write, flag re-armed on each real connect but
  NOT on a `Connected=true`-while-connected no-op, or a client that re-sends both would get a
  line per poll; probe seam `set_host_synchronized_probe()` for tests; #409). A new driver that caches a client-set time
  the same way calls it too.
- Pointing convention (#432): home = counterweight down, tube parallel to the polar axis
  pointing at the visible pole, counts offset `0x800000`, axis angles `a1`/`a2` in degrees
  from home in the increasing-count direction. **`HA = s * (a1/15) + k * (branch * 6 h)`
  and `dec = s * (90 - |a2|)`, with `s = +1` north and `-1` south**, where `branch` is the
  sign of `a2` away from the pole and, inside a two-count deadband of `a2 = 0` where the
  encoder cannot say, the branch the last goto or sync commanded
  (`branch_from_axis_locked()`, #459). The 6 h term is the
  counterweight-down home: the dec axis lies in the meridian plane there, so a dec-only
  rotation sweeps the HA = ±6 h circle and the meridian needs the bar horizontal
  (`a1 = ±90`); every reachable target keeps `|a1| <= 90`, which is the
  counterweight-never-above-horizontal rule falling out of the geometry. Its sign
  `k = s * eps` (`home_term_sign_locked()`) flips with the hemisphere like the `a1` term,
  because a mount facing the other pole is the same mount turned half a turn about the
  vertical, and with the board's dec-axis count sense `eps`, which is wiring, not
  latitude (#458). `eps` is **measured, per mount code** (`measured_dec_axis_sense()`):
  -1 for the EQM-35 Pro (0x32; south 2026-09-12 and a northern latitude setting on the same rig
  2026-09-19), +1 for the Wave 150i (0x45; the #432 report, north), +1 for the
  EQ-AL55i Pro (0x09; a reporter's mount at about +40, 2026-09-20, #579). Every other
  board keeps `k = +1`, the shipped model, which is 12 h out wherever that board's
  `s * eps` is -1; adding a board takes one reading on it, not a derivation. Two boards
  read +1 and one reads -1, so `eps` is per board and not a family constant, and the
  classic Synta boards (EQ6, HEQ5, AZ-EQ6, EQ5 Pro) are all still unmeasured (#579).
  The Wave 150i and the EQ-AL55i Pro south of the equator follow from geometry and have
  not been measured; a board measured only in the north constrains nothing there, because
  `s * eps = +1` (`k = +1`, so eps +1 in the north and -1 in the south) is also the unmeasured default. A per-device
  `decAxisSense` setting (`auto` default, `normal` = eps +1, `reversed` = eps -1;
  open-astro#582) overrides the table on connect and when `:e` fails; it sets eps,
  never k, and the connect log names the source (measured table / user override /
  unmeasured default / identify failed). The web UI shows the same source in the
  device Description, never the name (decision 0024) (`eps: measured`, `eps: override normal|reversed`,
  `eps: unmeasured default`, `eps: identify failed`), kept after a disconnect like the
  model, and the Sky-Watcher form has a Dec axis sense select. Pier side is
  `k * branch > 0` -> pierEast, the same reader, since the goto picks the side from the
  sky hour angle; the Dec rate and guide signs read `branch` alone, because dec does not
  involve `eps`.
  Tracking, `RightAscensionRate` and East/West pulses go through `ra_axis_sign_locked()`
  (counts up north, down south); goto deltas and AutoHome are mechanical and never apply
  it. `MoveAxis` is sky-referenced instead (positive primary = east, positive secondary =
  north; `sky_move_axis_rate_locked()`, open-astro#297). With `eps = +1` this is `indi-eqmod`'s `EncodersToRADec()` in both
  hemispheres (asserted in `test_skywatcher_pointing.cpp`); with `k = +1` it matches
  indi-eqmod in the north only and differs by 12 h in the south, and on the EQM-35 Pro
  the hardware backs this model, not indi-eqmod's default.
  **Do not judge this model by the driver's own reported RA/Dec, ConformU included: the
  driver reports what it commands.** It was established by driving an EQM-35 Pro to known
  axis positions and reading the tube's real direction off the mount (2026-09-12); those
  rows are in the driver comment and asserted in `test_skywatcher_pointing.cpp`. Extend
  that file with a new hardware row for any change here.
- **Motion limits (#436) are off by default and soft.** `minAltitudeDeg` and `meridianLimitMinutes` live in the catalog descriptor (`skywatcher_fields.h`); `util::MotionLimits` (`util/motion_limits.h`) is the pure decision. Only `SlewToCoordinatesAsync` (and so `SlewToTargetAsync`; the router serves `SlewToCoordinates`/`SlewToTarget` through the async forms and a bounded wait, #1660) check the altitude floor, throwing `InvalidOperation` (ascom-contract, "Telescope refusal order"); Park, FindHome, MoveAxis, Sync and PulseGuide are exempt from that check. The live guard (`run_limit_guard()`, its own `util::AsyncOperation` slot) watches MoveAxis and tracking while a limit is set and stops them on an inside-to-outside crossing through `set_tracking(false)` and `move_axis(axis, 0.0)` with `mutex_` released; it is edge-triggered, skips gotos, Park and FindHome, and `cancel_async_tasks()` joins it first. ConformU runs with both limits off.
- **Goto backlash compensation (#437) is off by default, covers gotos only, and is a fixed final approach.** `backlashStepsRA`/`backlashStepsDec` (microsteps, integer 0-100000, default 0) and `backlashEnabledRA`/`backlashEnabledDec` (default false) are in the catalog descriptor (`skywatcher_fields.h`) and the web form; a config without them behaves as before. Each axis has one approach side, fixed in `backlash_approach_sign_locked()`: RA the tracking direction of the site's hemisphere (counts up north, down south, as `ra_axis_sign_locked()`; while no site is set RA is not compensated, so Park and FindHome without a site send the plain goto), Dec increasing counts. When an axis is enabled with steps > 0 and a goto's move on it runs against that side, `dispatch_goto_locked()` sends the fast `:S` goto that many counts past the target, and the landing wait (`wait_for_slew_complete()`, through `send_final_approach_locked()`) sends the final leg once the first leg has landed by the rule every landing follows: `get_hardware_slewing_locked()` reads it stopped (a failed status read keeps the last answer for up to 10 s) and its count holds still across `kLandingSettle` (`wait_axis_stationary_locked()`). The leg is a slow GOTO (`:G` mode `2`) through `dispatch_goto_locked()`, under the goto's own motion claim and on the owing axes only (so it opens with that dispatch's `:K`), in the approach direction back onto the unchanged target, at a speed derived from the board's own `:s` (worm steps; a sixteenth of a worm turn per second, held under the slow-mode ceiling) and `:a`. A goto already in the approach direction, or of under one count, sends the same commands as before. **The driver never writes the position register (`:E`) for compensation**: the register always counts the motor, so a reversal, compensated or not, leaves it at most one gear gap from the output shaft and nothing builds up. The first design took up the slack before the move and then put the register back with `:E`; tracking, guide pulses and MoveAxis reverse the axis without compensation and never undid that shift, so the reported position could drift by the slack on each cycle (review of #437). The owed final leg carries the goto's motion claim: an AbortSlew cancels it, a MoveAxis, a pulse or a newer goto takes it, and the leg is dropped unsent, and a landing wait that gives up sends nothing. An earlier version polled `:f` itself and sent the leg the moment it read stopped, which skipped both rules: one failed read failed the goto with the mount `steps` past the target, and a leg sent while the last counts still arrive lands in the EQM-35 Pro window `kLandingSettle` exists for (review of #437). Only gotos that end in `wait_for_slew_complete()` are compensated (sky gotos and their landing refinements, Park, the count-frame FindHome); the AutoHome hunt passes `compensate_backlash=false` and waits on its own loop. The final leg runs while tracking is stopped and after the RA aim-ahead target was computed, so its duration shows up as RA lag at landing; a two-leg landing is not taken as a sample of `goto_overhead_seconds_`. `:s` is read at connect only for an enabled axis; a board that rejects it (Wave 100i) or answers 0 (EQ-AL55i) leaves that axis uncompensated with a WARN. **Guide pulses (`PulseGuide`) and rate motion (`MoveAxis`, `RightAscensionRate`/`DeclinationRate`) are deliberately not compensated** (CTO decision): autoguiders (PHD2 Dec backlash compensation, NINA) measure and correct backlash themselves, so a driver-side compensation would double it and make the guider oscillate, and a continuous move has no target to land on. A later issue may add rate or pulse compensation behind its own flag. Tests: `test_skywatcher_backlash.cpp`, over the fake mount's gear gap (`set_gear_gap()`, `shaft_degrees()`), which separates the motor the register counts from the shaft the sky sees, a coasting landing (`land_short_by()`, `commands_while_coasting()`) and a failed status read (`fail_status_replies()`).
- The driver's blocking `slew_to_coordinates()` is not reachable over HTTP (the router serves the synchronous forms through the async calls, #1660). Called directly, one superseded by a newer motion claim (a goto, Park, FindHome, MoveAxis or pulse that takes its axes) can throw `InvalidOperation` while the hardware GOTO continues to its target; the error reports that the synchronous wait lost ownership and does not prove the mount stopped. A Tracking or TrackingRate write does not supersede it (next bullet).
- **A goto that loses an axis ends, and the driver's flags follow the axes (#3903).**
  - *Interrupted goto.* A MoveAxis on either axis (or a sync) takes the goto's motion claim. The async body checks
    that claim before its dispatch, in both waits and when a call throws, as the synchronous slew does, and ends
    through `end_interrupted_goto_locked()` with no further goto and no error; MoveAxis itself drops the goto's flags
    the same way. The other axis's leg runs on until it lands or the jog ends (#3306), and `axis_busy_locked()`
    counts it, so a rate write there waits. `Slewing` holds true until a poll or a stop-wait has seen each axis out of
    its leg (`ended_leg_axes_`), also when a stop of the jog has already ended the leftover. An axis with a jog of its
    own is no leftover: the end of the other jog leaves it alone. The end of a Dec jog restarts the RA drive the goto had stopped
    (`ra_drive_missing_locked()`, not while a rate write waits to start RA itself). The MoveAxis cap restores nothing:
    `Tracking` then reads false (`leaves_ra_stopped_locked()`), as after a `MoveAxis(axis, 0)` whose stop body gets
    no thread. A jog whose start fails for any other reason than a newer command (a failed
    AbortSlew that cancelled it counts as such a failure) stops
    its axis, and the goto's other one, through `stop_jog_locked()`, and `Tracking` reads false when that leaves RA
    stopped. When that stop fails too, the jog keeps `Slewing` and gets a new cap (#3921). If the jog had taken its
    axis from a goto or a FindHome, the stop check also sends the stop to both axes again: the search of an AutoHome has
    no target, so its other axis would turn until the cap. The check ends the jog once the axis rests. An AbortSlew that
    fails takes the axes from that check and starts its own.
    A renewal that a slew or a Tracking write overtook ends the jog: that command owns the axis. `jog_serial_[axis]`
    (`take_over_axis_locked()`) names the MoveAxis command that has the axis; the cap and the stop body check it.
    An AutoHome checks its claim in `autohome_sleep()`: after a jog it sends no further phase and fails with
    "FindHome failed". The end of a FindHome stops both axes, so each of its exits (the end of the settle time, the
    180 s or 300 s limit, a failure) first waits until the client ended the jog (`wait_for_jog_end_locked()`, #4018).
    The verified stop at a limit releases the locks, so a jog can start there too: the check then sends no stop, and it
    runs again after the jog (`fail_phase_at_deadline_locked()`).
    A FindHome body still dispatches its first move after a jog that came
    before it ran. When the stop of that jog came before the body too, the body sends no motion and fails with
    "FindHome failed" (`find_home_overtaken_locked()`); after an AbortSlew it ends without an error.
  - *Tracking and TrackingRate written during a goto* send nothing while the goto owns RA
    (`goto_drives_ra_locked()`, `set_tracking_during_goto_locked()`): the goto reaches its target, and the landing
    tracks at the new rate or leaves RA stopped. An RA stop there would take the goto's claim and end it short.
    From AbortSlew on, RA is not the goto's (`util::MotionOwner::slew_owns_axes()`), although its body may still be
    ending and `slew_running()` true: a `Tracking` write then goes to the mount at once.
    `Tracking` = false on a faulted link is the exception: its stop goes out at once (#2068) and ends the goto.
  - *A tracking restart that fails in the background* (after a jog, after a landing, in the post-slew rate check)
    goes through `fail_tracking_restore_locked()`: `Tracking` reads false when RA is left stopped, and `Slewing`
    raises the error until the next motion command. A restore that a newer command overtook stores nothing.
  - *The DeclinationRate offset follows Tracking.* Where RA is left stopped and `Tracking` goes false for it, the
    offset ends too (`drop_lost_tracking_locked()`): a restore that failed, a jog that `stop_jog_locked()` ended, a
    `MoveAxis(axis, 0)` with no thread, a pulse that ends on a faulted link. A stop of Dec that fails stays owed
    (`dec_stop_`) and joins the stored error. The time limit of an RA MoveAxis alone leaves the offset running (#4048
    below). When a newer command takes RA alone from a restore, the restore still starts the offset while Dec is its own
    (`start_owed_dec_offset_locked()`), because an RA command never does. A refusal there is only logged: RA is the
    newer command's, so the restore must not end as one that left RA stopped. A goto whose stop of Dec throws leaves
    that stop owed (`dec_stop_`), because the offset may still turn Dec. `dec_offset_running_` goes false where a goto,
    a jog or a pulse that runs on takes Dec, so `dec_offset_missing_locked()` sees an offset that nothing puts back and
    the same `DeclinationRate` or `Tracking=true` again starts it.
  - *RA with a commanded rate of zero has no rate to change in place.* After a Dec jog ended a goto, RA stands still or
    ramps down in GOTO mode, and the `:J` of an in-place RA pulse drove it on to the target of that goto. So
    `pulse_guide()` takes the stop-wait and the full start (`ra_pulse_restart`) there. Not while a `Tracking=false`
    waits for RA to stop: the restart would take RA from it (#4034), and the pulse then sends RA nothing.
  - *AtHome* ends in `set_commanded_rate_locked()`, which every speed-mode motion passes (tracking, a rate offset, a
    pulse, a jog); gotos clear it in their initiators. FindHome returns early only with `AtHome` true and both axes
    read within 0.1 degrees of home, so after `Tracking` true it goes home and turns tracking off.
  - Tests: `test_skywatcher_motion_state.cpp` and the two `(#3903)` cases of `mount_scenarios.h`. Fake-only: the
    bare-mount check is open.
- **Sync** uses the controller's own `:E` set-position command (motors must be fully
  stopped — the driver pauses tracking around the write), never a driver-side offset.
- **Sync is bounded (#2407, maintainer decision 2026-11-24).** A Sync more than `max_sync_offset_degrees()`
  (per-device `maxSyncOffsetDegrees`, #2642: 1 to 30 deg, default `util::kMaxSyncOffsetDegrees`, 5 deg; on the sky, `util::check_sync_bound()`) from where the mount points is refused with InvalidValue and
  writes nothing, checked before any pulse is cancelled. The board has no sky reference at power-up, so the first
  Sync after each Connect is exempt: it sets the reference (`sync_reference_set_`, cleared by
  `reset_runtime_state_locked()`). Every later Sync in that session is bounded. The bound and the MoveAxis cap
  are per-device settings (#2642, `maxSyncOffsetDegrees` and `moveAxisTimeLimitSeconds`).
- **AbortSlew's stop check** (`run_abort_verify()`) is what confirms an acked `:L`. It checks each axis until that axis
  rests or a newer command or stop takes it (#4018). When the check cannot start
  (its thread is refused), the next Slewing read raises "the stop could not be confirmed" and the next connect still
  owes the stop.
- **Pulse guiding**: RA pulses while tracking are done by changing the RA step period
  in-place (`:I` is legal during slow-mode motion), then restoring the sidereal preset —
  the axis never stops. Dec pulses (and RA while its drive runs in bursts; Tracking off refuses a pulse, #3909) are software-timed
  speed-mode nudges. Position override accumulation as per the SynScan lessons. A pulse-end restore (and the
  dispatch-failure recovery) whose RA drive is in the duty regime (`ra_drive_needs_duty_locked()`: a duty rate
  pre-armed by a `RightAscensionRate` or `SiteLatitude` write during the pulse, or a sub-floor or zero effective
  rate) goes through `apply_ra_drive_locked()`, which stops RA for the duty worker, and skips the post-stop rate
  verify; a `:I` write there clamps at the floor rate (#1720).
- **A background body never starts RA, or claims it, inside a `Tracking=false` stop-wait (#4034).** The setter claims
  RA, sends `:K` and waits with the lock released while `tracking_` still reads true. A new claim ends that wait with
  "superseded" and leaves Tracking on. So the duty worker (burst start, the stop of a burst that lost RA, its exit
  stop) reads `tracking_write_waits_locked()`, which counts a `Tracking=true` that waits too (#4048), and the pulse task,
  the MoveAxis stop body and the post-slew rate check read `tracking_effectively_on_locked()`, never `tracking_` alone.
  In a test, make a duty-cycled RA with `RightAscensionRate` 0.99, not
  with the rate that cancels the drive: arm64 Release fuses the multiply and add and leaves about 1e-19 deg/s (duty
  bursts), where other builds get exactly zero (no bursts).
  A duty worker that ends inside that wait leaves its RA burst in `ra_burst_left_`; the next worker takes it over and
  stops RA if the setter's stop did not land, also while a Dec jog blocks new bursts (#4070).
- **The last Tracking write decides Tracking, also across a wait (#4048).** `set_tracking_locked()` is the one place
  that starts or stops the drive. It writes `tracking_` in the lock hold in which its wait for RA ended with the claim still
  held, and `dec_offset_running_` in the same way for Dec, never later. A `Tracking=false` is no no-op while a
  `Tracking=true` or a restore waits for RA or Dec (`tracking_on_pending_`), nor a `Tracking=true` while a `Tracking=false` waits
  (`tracking_off_pending_`): it takes RA, and the older wait ends as superseded. An older restore that lost Dec only
  leaves Dec to the newer command. Open gap: the older wait sleeps on for up to 50 ms after it lost RA and still counts
  in `tracking_off_pending_`, so a Sync in that time turns a newer `Tracking=true` off. Consequences:
  - A `RightAscensionRate`, `TrackingRate`, `DeclinationRate` or `SiteLatitude` write while a `Tracking=false` waits for
    RA is stored and sends nothing (`tracking_effectively_on_locked()`): its start would take RA from that wait. When
    that `Tracking=false` fails, Tracking stays on, and it applies the DeclinationRate offset of the write to Dec
    (`dec_write_`, `apply_dec_write_locked()`), unless a newer command has Dec.
  - A Sync that takes RA from a waiting `Tracking=false` starts no tracking after its write: Tracking reads false.
  - During a GOTO, Park or FindHome that has RA, `Tracking=false` sends nothing. A Park and a FindHome end with Tracking
    off, so the motion goes on to its end. On a faulted link the stop goes out and ends the motion (#2068).
  - `Tracking=true` while Tracking reads true is a repeated value (clients send it as a keep-alive). During a FindHome it
    sends nothing, and the FindHome reaches home. A FindHome that found Tracking on reads so to its end, an AutoHome only
    until RA has stopped for its first phase.
  - `Tracking=true` while Tracking reads false is a new command. A Park refuses it (`InvalidWhileParked`). It takes the
    mount from a FindHome: `end_find_home_locked()` stops the axes that the FindHome drives and ends it before its body
    wakes, as AbortSlew does. A body that fails later would stop RA and write `tracking_` under the newer command. RA
    then tracks, and Slewing raises "FindHome failed". A Sync that failed took both axes from the FindHome and may have
    stopped neither, so the function stops each axis that no MoveAxis has.
  - The end of a MoveAxis over a FindHome restores neither RA nor the DeclinationRate offset: Tracking reads false.
  - `Tracking=false` stops a DeclinationRate offset, but not a MoveAxis or a pulse that has Dec. The time limit of an RA
    MoveAxis turns Tracking off and leaves the offset running, so `Tracking=false` is no no-op then either
    (`dec_offset_moves_locked()`): it stops Dec and sends RA nothing.
  - When RA has stopped and the stop of Dec fails, the call throws and `tracking_` stays false: only the stop of Dec is
    owed (`dec_stop_`), and no command but `Tracking=true` starts RA. `Tracking=false`, `DeclinationRate=0` and a
    TrackingRate write send that stop again, also after an AbortSlew that failed. A Sync or a new
    start on Dec settles it. A command that takes Dec and cannot stop it (a PulseGuide, a Sync) does not: `dec_stop_`
    stays set, whatever its claim reads. The limit guard runs while the offset runs, whatever Tracking reads
    (`drive_moves_locked()`).
  - A `RightAscensionRate`, `TrackingRate` or `SiteLatitude` write that turns RA round, or changes its speed mode, stops
    RA and starts it again (#4388, `note_failed_ra_restart_locked()`). When the board refuses that start, the write
    raises its own error (`Slewing` raises nothing), Tracking reads false, the offset stops, and `Tracking=true` starts
    RA again. When the stop itself fails, RA may still turn: Tracking stays true until a poll shows RA at rest
    (`ra_stop_`), and the offset of the write still goes to Dec. Not over an armed duty rate, because the duty worker
    drives RA on and RA rests between its bursts. A Dec MoveAxis that ended a goto owes the start of RA, so a refused
    write under it leaves Tracking on, but not when that MoveAxis has ended before the refusal.
  - A goto, Park or FindHome that failed, and whose stop after that failed too, leaves nothing in `ra_stop_` (#4395):
    Tracking reads false at once, also while RA still turns, because the stop check sends RA the stop again (below).
  - An AbortSlew or a goto that fails and has stopped Dec ends the DeclinationRate offset
    (`end_stopped_dec_offset_locked()`), so the offset does not hold Tracking true over RA at rest. The stop stays owed
    (`dec_stop_`), because Dec may answer it and run on (#2407): `Tracking=false` and `DeclinationRate=0` stop Dec
    again. An offset under the slow-mode floor goes on in its bursts after such an AbortSlew. After a failed goto
    Tracking is off, so no burst starts (#4395).
  - Open gap: while Tracking reads false over a stop of RA that is owed (`ra_stop_`), a `DeclinationRate` write other
    than zero starts Dec, also at the same rate, and Tracking then reads true over RA at rest. `Tracking=true` starts RA.
  - No poll turns Tracking false while a DeclinationRate offset runs, because the offset ends with `Tracking=false`. An
    offset whose own stop is owed (`dec_stop_`) does not hold Tracking true.
  - When RA tracks and the start of the DeclinationRate offset fails, the call throws, `tracking_` stays true and
    `dec_offset_running_` goes false. `Tracking=true` or the same `DeclinationRate` again is then no repeated value
    (`dec_offset_missing_locked()`): it starts the offset, or throws again, and leaves RA alone. A stop of Dec is owed
    too, because Dec may still run at an older rate. While a start waits for Dec the flag is true, so a repeated value
    does not end that wait.
  - A Sync that fails after it stopped RA leaves a stop in `ra_stop_`, so Tracking reads false once a poll sees RA at
    rest, and `Tracking=true` starts RA again.
  - A Tracking write that takes RA from a MoveAxis ends that MoveAxis (`end_overtaken_ra_jog_locked()`): Slewing reads
    false, and the leg of an interrupted GOTO stops too. `Tracking=true` with Tracking already true leaves the jog alone.
  - A MoveAxis has its axis from its claim on (`MotionOwner::jogging()`), not from its start. No offset, rate write or
    duty burst takes the axis while the MoveAxis waits for it to stop. A duty worker that ends (each rate write replaces
    it) sends no stop to an axis that a MoveAxis, a pulse or a slew has.
- **A live `:I` on a running axis is not always applied** (EQM-35 Pro, MC firmware 3.39,
  2026-09-06): the board stores the preset (`:i` reads it back) but the motor keeps its old
  rate. Every live in-place `:I` is therefore followed by a `:J` re-latch (INDI does the
  same), and the driver sample-verifies the rate over ~450 ms (`verify_live_rate_or_rekick`)
  and resends `:I`+`:J` if the axis did not change speed. **Except on the EQ-AL55i Pro
  (0x09, `live_rate_change_needs_relatch()`, open-astro#666):** there a bare `:I` applied
  16 of 16 times, and the `:J` is not free: each one re-anchors the board's trajectory on
  the encoder, stepping the tracking RA axis by the servo's following error (~2 counts,
  sign set by the mount's balance), which put ConformU's 5 s E/W pulses outside tolerance.
  That board skips the re-latch at every live-rate site (pulse dispatch and restore, the
  rate setters, the dispatch-failure recovery); the verify and its `:I`+`:J` resend stay,
  so 0x09 still sends a `:J` (and takes its ~2-count step) whenever the verify finds a
  stalled `:I` -- up to twice on a long pulse (dispatch and post-stop).
  Add a board to that exception only on the same evidence: bare `:I` applied on hardware
  AND a measured `:J` position step. The measurements are from MC firmware 3.48; the
  3.46 readings in `FakeMountProfile::eq_al55i()` are from the same mount before its
  firmware update (see the EQ-AL55i Pro firmware release notes below). Pulses ≥ 1.5 s verify inside the
  pulse task (the window is deducted from the pulse; shorter pulses rely on the kick alone,
  or on 0x09 on the bare `:I`);
  the `RightAscensionRate`/`TrackingRate` setters cannot wait 450 ms inside a property call,
  so they start a one-shot body on the `rate_verify_` slot (open-astro #248). Every RA-taking
  path ends it WITH `mutex_` held through `cancel_rate_verify_locked()` (setters, Tracking
  off, `stop_axis_and_wait_locked`, pulse dispatch, AbortSlew; disconnect cancels and joins
  the slot): `cancel()` never joins, so the body takes `mutex_` for its resend and sends
  it only while the epoch it was started with (`rate_verify_epoch_`, bumped under `mutex_`
  by every start and cancel) still matches. A cancel landing between the body's last wait
  and its resend therefore cannot put `:I`+`:J` into an axis a pulse or a stop now owns.
  The pulse body's own post-dispatch and post-restore checks resend the same way, gated on
  its slot context.
- **EQ-AL55i Pro motor-board firmware release notes** (Sky-Watcher's own changelog, copied
  verbatim; append each new version here). Both versions on record ran on the same mount.
  3.48 lists no motor-control change, so motor behaviour measured on either version is
  taken to hold for both:
  - **3.48**: "Support upgrading the Wi-Fi module's firmware." (the only change listed)
  - **3.46**: the first version on record (`:e` -> `=032E09`, `FakeMountProfile::eq_al55i()`).
- `:f` status nibbles: char0 bit0 speed-mode/bit1 CCW/bit2 fast; char1 bit0 running/bit1
  blocked; char2 bit0 init-done/bit1 level switch. Slewing = running AND NOT speed-mode
  on either axis (a tracking axis is not slewing).
- **The `:i` step-period readback is a diagnostic only** (`set_step_period()`): it WARNs
  on a mismatch with what `:I` wrote and never resends or throws. It turns itself off for
  the connection when a board rejects `:i` with `!0`, and **per board when `:i` answers but
  means nothing** (`step_period_readback_usable()`, open-astro#686): the EQ-AL55i Pro (0x09,
  MC 3.48) answers `=FFFFFF` on both axes whatever was written, including while `:j` shows
  the axis at the written rate, which logged a false mismatch on every checked write. Add a
  board only on the same evidence: `:i` disagreeing with `:I` while the axis runs at the
  written rate.
- Connect sequence: `:e` version, `:a`/`:b`/`:g` per axis, then `:F` init (with `:E` home
  stamp) ONLY when the status reports not-initialized — never re-stamp an aligned session.
- **Wave USB port is STM32 CDC-ACM** (`0483:5740`, `/dev/ttyACM*`, by-id name
  `usb-STMicroelectronics_STM32_Virtual_ComPort_...`), NOT a ttyUSB bridge chip. The
  auto-detect scan must include STM32/STMicroelectronics in the candidate filters and cover
  `/dev/ttyACM*` as well as `/dev/ttyUSB*` (the shared scan lists every ttyUSB node before any ttyACM node). Baud rate is irrelevant on CDC-ACM.
  Hardware-verified: `:e1` on the Wave 100i replies `=033A44` (MC firmware 3.58.68).
- **Park and MoveAxis(axis, 0) are asynchronous initiators** (ConformU 4.5 STANDARD timing,
  1 s target): a blocking park slew (19 s) and a blocking stop-and-wait in MoveAxis(0)
  (1.2 s deceleration ramp) both failed timing on real Wave 100i hardware. Park dispatches
  the slew in the background (AtPark turns true on completion); MoveAxis(0) issues the stop,
  keeps Slewing true via the manual flag, and a background task clears it and restores
  tracking once the axis reports stopped. This applies to every telescope driver.
- ConformU needs a real site. Since #1474 a Sky-Watcher device with no site connects
  and then fails every pointing test with `InvalidOperation`, whose message names the
  missing fields (from #274 to #1474 it refused `Connected` outright).
  Set the observing site in the web UI before validating. Before #274 the site collapsed
  to 0,0 instead and the CheckMethods slew tests aborted with "highest elevation
  available is below the horizon".
- Web UI: `skywatcher`-prefixed field names; network field is `udpPort` (NOT `tcpPort`).
- ConformU 4.5.0 validated on Wave 100i over **both transports** (Linux arm64): USB (dev PC)
  and Wi-Fi UDP (Raspberry Pi CM4 joined to the mount AP) — 0 errors, 0 issues, 0 timing
  violations each; slews within the ±10 arcsec tolerance.
- **Async-initiator self-deadlock trap (Park)**: making `Slewing` report true while
  `parking_` (so pollers never see the Slewing-false/AtPark-false gap) breaks the park
  task itself if its completion wait polls the same accessor — it can never observe
  "stopped" and times out (ConformU: "Failed to park within 300 seconds"). The internal
  wait must poll a hardware-only variant (`get_hardware_slewing_locked`).
- **PulseGuide is also an async initiator**: the axis dispatch (stop-and-wait on a
  ramping axis + possible UDP retries) took 1.79 s synchronously; it now runs inside the
  background pulse task with `IsPulseGuiding` already true at return. A dispatch that fails there
  (#3907), and a pulse that cannot stop its axis or put RA back on its drive rate (#4328), are kept in
  `pulse_errors_`, one text per axis (0 RA, 1 Dec), and `IsPulseGuiding` raises it. The next accepted PulseGuide on
  that axis, an AbortSlew whose two stops are answered, or a disconnect or connect ends it; `MoveAxis(axis, 0)`, the
  time limit and a Tracking write do not. A pulse the client ended meanwhile keeps nothing.
- **A pulse whose stop fails three times leaves its axis to the MoveAxis cap (#4328, fakes only).**
  `note_pulse_ran_on_locked()` stores the error, holds `Slewing` true and arms the cap, in the lock hold of the last
  try, so a Tracking write that waited behind that try finds the note and takes RA from the cap. A later stop of the
  same pulse that lands ends all three. The cap starts as the last thing the pulse body does, with no lock held, and
  `cancel_async_tasks()` joins the caps after the pulses. No limit guard starts there: its stop calls `move_axis()`,
  which joins the pulse slot. A verified stop by the cap turns Tracking off when it stopped RA, as for a MoveAxis, and
  adds no text to `Slewing`. A pulse that did not start leaves the same error and cap when its axis may turn all the
  same (`axis_unstopped_`): its start failed and so did the stop after it, or it took RA from a failed pulse and could
  not stop it either. An RA that only misses its drive rate gets the error and no cap: Tracking is on and has RA.
- **AutoHome (home index sensors)**: the Wave reports feature bit 0x04 (":q" data
  0x000001 -> 0x100C) on both axes. FindHome ports the EQMod AutoHome procedure:
  arm the indexer (":W" data 0x000008), read it (":q" data 0x000000 -> 0 below /
  0xFFFFFF above / latched count), hunt the edge, approach from below, then
  `:E`-stamp kHomeCounts at the sensed mark. Count-frame home (goto 0,0) is the
  fallback for boards without the bit — and is NOT physically meaningful unless
  the mount was powered on at home (a killed ConformU run mid-sync can shift the
  frame; this is why AutoHome matters).
- **Tracking rates**: Lunar/Solar are just different step-period constants
  (live `:I` change while tracking). **RA/Dec rate OFFSETS are supported**
  (issue #214): RightAscensionRate is SUBTRACTED from the drive rate
  (RA = LST − HA), DeclinationRate flips sign on the east branch (a2 ≥ 0,
  dec = 90 − a2), sub-floor Dec rates duty-cycle floor-rate bursts on a 3 s
  period (~140 ms stop-landing compensation), reads hold the dead-reckoned
  model while offsets run, and offsets zero on a drive-rate change (setters
  throw InvalidOperation off Sidereal). The two "hardware anomalies" that
  originally deferred this (Dec undershoot 40→16 as/s; ~45 arcsec RA count
  jumps after in-place `:I` writes) were bench-DISPROVEN on 2026-08-23: direct
  UDP measurements show Dec tracks 5–320 as/s within 0.2% and zero `:j` count
  glitches across 120 reads interleaved with `:I` writes. Both symptoms were
  artifacts of the pre-#216 refinement-goto races, not the motor controller.
- **No read freezes — ever**: the old 10 s post-slew/post-sync/pulse position
  overrides masked a real GOTO landing error (~3 arcmin east: axis targets were
  computed with LST at dispatch, not arrival) and corrupted every ConformU 4.5
  endpoint measurement (rates, pulse displacement, sync return). Cures that
  replaced them: (1) gotos aim at the ARRIVAL-time LST and refine to an
  8 arcsec deadband; (2) reads dead-reckon `cached + commanded rate x elapsed`
  between hardware polls (kills the LST-vs-stale-cache sawtooth and count
  quantization); (3) LST uses sub-second time (whole-second truncation stepped
  RA in 15 arcsec jumps); (4) sync computes its frame AFTER the axes stop,
  aimed at the tracking-restart moment (a pre-stop frame is stale by the whole
  1-3 s pause -- ConformU saw a constant ~79 arcsec return error).
- ConformU 4.5 **physically measures pulse-guide displacement** (Dec moved,
  RA unchanged) -- a driver that freezes reads during the pulse fails with
  "The declination axis did not move".
- **Getters and `DeviceState` are served from a polled snapshot, never from the board**
  (open-astro#1011, [decision 0010](../../docs/decisions/0010-snapshot-served-state.md)). One
  status poll runs for the life of the connection (100 ms start to start, on the task clock) and
  fills `util::StateSnapshot<PolledFrame>`; position, pier side and hardware Slewing read it, and
  `DeviceState` stamps `TimeStamp` with the frame's measurement time through
  `TelescopeDriver::device_state_age()`. A new position or status getter calls
  `serve_position_locked()` / `served_frame_locked()`, never `refresh_position_cache_locked()`:
  that is the control-path direct read (goto planning, the stop waits, `get_hardware_slewing_locked(false)`
  for landing detection) and the limit guard's fallback while the frame is stale (over 200 ms).
  A model re-anchor must drop the poll in flight (`drop_poll_in_flight_locked()`); anything
  that changes what the board's registers or motion mean (a sync or other invalidation, the
  end of a slew) must also mark the status flags not current (`note_model_write_locked()`,
  `set_slewing_cached_false_locked()`); do not assign `slewing_cached_ = false` directly. No
  getter re-reads the board to clear that flag any more, so every operation that sets it clears
  it when it ends, AutoHome and a failed or superseded synchronous slew included: a flag left
  set keeps the axes busy (rate offsets deferred, the limit guard exempt). An
  asynchronous initiator (Park, FindHome, `SlewToCoordinatesAsync`, MoveAxis) never waits on a
  position read: it invalidates with `read_back` false, MoveAxis anchors the model where it
  changes a rate (`advance_model_anchor_locked()`), and the next poll re-measures. A poll sample
  older than the model's anchor is never adopted. Past [decision 0009](../../docs/decisions/0009-link-loss-and-relink-policy.md)'s
  30 s bound the link is lost (`NotConnected`, `Connected` false); a stale frame younger than
  that is served. A test that rendezvouses with a task on a `FakeTaskClock` counts the poll as
  one waiter that is always parked (`kPollerWaiter`), or pauses it with
  `set_status_poll_paused_for_testing()`.
- **Stops go out on a faulted link; starts do not** (open-astro#2068, [decision 0009](../../docs/decisions/0009-link-loss-and-relink-policy.md)).
  While the fault latch is set (`Connected` true), `AbortSlew`, `MoveAxis(axis, 0)` and `Tracking=false` skip the
  `check_writable_locked()` refusal (`check_stop_allowed_locked()` keeps only the `NotConnected` check, so a lost link still
  sends nothing) and send their stop frames best effort. A reply that comes clears the latch as for any exchange and the
  call succeeds; a stop whose reply fails ends the call with the fault `DriverException`, sent but unconfirmed.
  `AbortSlew` tries both axes' `:L`; before them it cancels both axes' motion claims and the rate verify, and when a stop
  fails it leaves the MoveAxis flags, the MoveAxis caps and the MoveAxis stop bodies untouched, owes
  the next connect a stop (an answered AbortSlew, or the stop check once it verifies the stop, settles it) and keeps an interrupted goto's other axis with the jog
  (`leftover_`, #3921). A slew that no jog interrupted has nobody else to end it: Tracking goes off and AbortSlew's stop
  check (`start_stop_check()`) sends the stop again to both axes and holds Slewing until they rest. After a failed AbortSlew
  of a jog, RA can stand still while the jog on Dec runs: Tracking then reads false from the first poll that sees RA at
  rest (`ra_stop_`, #4048), and `Tracking=true`, the end of the jog or a second AbortSlew starts RA again. When the board
  refused the stop of RA, RA tracks on and Tracking stays true. Its tracking restore is
  a start: skipped while faulted, and after an acked `:L` clears the latch the position read-back before the gate
  (`invalidate_position_cache_locked()`, eager) runs the board-restart check, so a restarted board is latched and sent
  no `:G`/`:I`/`:J`. A pulse whose dispatch failed or that ends runs the same check before each drive restore and before
  it gives the axis back, since its own stop may be the reply that cleared the latch (#3921). Every start (non-zero `MoveAxis`, slews, `Tracking=true`, `PulseGuide`, Park, FindHome, the duty
  burst start) stays refused with the fault text and sends nothing. `run_limit_guard()` keeps a failed stop owed (not on
  `NotConnected`) and resends it on each later guard tick (a tick with a sample too) while that axis or tracking still runs, until a
  stop is acked or the link is lost. Tests: `[stop-while-faulted]` in `test_skywatcher_link_loss.cpp`.
- **A board restart is found from the poll, not only after a link fault** (open-astro#4009). A power cut shorter than
  the three failed exchanges that latch a fault leaves no recovery to check, so `adopt_frame_locked()` also asks for
  `check_board_survived_recovery_locked()` when a frame reads the `:f` initialization bit cleared after the session has
  read it set. The probes decide, so one bad reply latches nothing, and a board that never reports the bit connects
  without a fault. An EQM-35 Pro that had restarted answered `:J1` with `!4` (not initialized) and still turned RA, so
  `start_speed_motion_locked()` sends `:K` after a `:J` that failed, and `Tracking=false` with tracking already off
  sends `:K1` when the last poll read RA turning at a speed with no command that owns it.
- **A DeclinationRate offset can outlive its session** (#4394, fakes only). After a link loss shorter than the #521
  window, or a killed service, a new session finds both axes turning, sends no stop and reads `Tracking` false and
  `DeclinationRate` 0. The connect notes a Dec that it left turning at a speed (`dec_survived_`), and so does the
  stop check of a driver motion (#4395, below), until a stop-wait or a poll reads Dec at rest. Until then every
  `Tracking` write (also one of the state that already holds) and `DeclinationRate = 0` go through
  `stop_surviving_dec_locked()`: it asks the board with one `:f2`, not the polled frame, and sends `:K2` when Dec still
  turns at a speed and no goto, Park, FindHome, MoveAxis or pulse has it. A
  `Tracking=true` does so before it starts RA, so a stop that fails leaves Tracking as it was and RA alone. A refused
  `:K2` fails the call, and so does a `:f2` that fails, after which no stop is sent; the next call tries again. A Dec in
  GOTO mode is left alone. `TrackingRate` and `RightAscensionRate` writes and `MoveAxis(1, 0)` do not stop that Dec, nor
  does `DeclinationRate = 0` at a `TrackingRate` other than sidereal, which refuses it. A
  deliberate Disconnect stops both axes. The owed stop of this session's own offset (`dec_stop_`) is another record: it
  goes out with no look at the board, so it would also stop a Dec at rest or in GOTO mode. `stop_surviving_dec_locked()`
  does not invalidate the last frame: a `Tracking=false` before the next poll looks for RA in it (#4009), and with a
  frame that is not current it left RA running.
- **Locks: getters never wait on the wire** ([decision 0016](../../docs/decisions/0016-getters-never-wait-on-device-io.md),
  #1530). Order: `transition_mutex_` (`set_connected()` against `set_connected()`; no getter takes it) -> `duty_transition_mutex_` (`start_duty_worker()` against `stop_duty_worker()`, held across the duty join; no slot body takes it) -> `io_mutex_`
  (the operation lock) -> `mutex_` (the state lock, a leaf) -> the protocol wrapper's own lock. Every member that
  reaches the board holds `io_mutex_` for the whole command through a `StateLock` (Mode::Io, the default), which
  also holds `mutex_`; its `unlock()` releases both, so the places that let other commands in (a sleep, a join)
  are unchanged. Every exchange goes through `Wire` (`wire()`), which drops `mutex_` for the call and takes it back
  after (the shared `util::LockGate`, #1729; a full lock table refuses the `StateLock` with `DriverException`
  before it takes any lock, decision 0016 Rule 6, #1730), so `mutex_` is never held across serial or UDP I/O and the multi-step sequences stay together under
  `io_mutex_`. A getter takes `mutex_` alone (`StateLock::Mode::State`) or nothing: `Connected`, `SiteLatitude`
  (an atomic like `SiteElevation`), `SiteLongitude`, `SiderealTime` and `UTCDate` never touch `mutex_`. The last
  three read `client_clock_`, one leaf-locked snapshot of the client UTCDate offset (with its anchors and
  discipline flags) and the site longitude, so a read sees the old state or the new one, never an old offset with a
  new longitude; the setters write it under `io_mutex_` and `mutex_` too. A new member that reaches the board takes
  a default `StateLock` and calls `wire()`, never `protocol_->` directly; a new getter takes `Mode::State` and must
  not call `wire()`. While a connect runs (`session_connecting_`) a getter reads `NotConnected` (`Connected` false)
  instead of waiting for it; the connect's own thread passes `check_connected()` because it holds `io_mutex_`.
  Tests: `test_skywatcher_getter_locks.cpp`. The `FakeTaskClock` goto pump (`skywatcher_fake_clock.h`) jumps only
  while the poll and a goto body are parked on the clock, since a getter no longer queues behind the dispatch.
- **SlewSettleTime runs once per operation, after its last motion (open-astro#3669).** A goto settles after its
  landing refinement, tracking restart and rate check (`settle_after_goto_locked()`), with Slewing still true; Park and
  the count-frame FindHome settle after their landing. Never settle between a goto leg and its landing check: tracking
  is off there, so the sky moves on, the check reads a miss and each re-goto settles again. The mount tracks in the
  settle time, so the limit guard runs there (`tracking_restart_pending_locked()`).
- **Two stopped axes are no proof of a landing (#3987).** A stall or a stop from another controller ends a GOTO short.
  Before `parked_` or `at_home_` is set, the body reads both axes again and compares them with the axis angles it sent
  them to (`axes_at_locked()`, 0.1 degrees on each axis): Park after the settle time and the tracking stop, the
  count-frame FindHome at the same point, and AutoHome before it writes home into the count frame with `:E`. Outside
  that, the body throws: Slewing raises the error, AtPark and AtHome stay false, and a second command works. 0.1 degrees
  is wide for a good landing (the largest measured residual is 11 counts, 1.5 arc seconds). Tests: the `(#3987)` cases
  in `test_skywatcher_async_slew_failure.cpp` and the `StoppedParkRaises` scenario. Fake-only: no hardware check.
- **Slewing must be a STATE FLAG spanning the whole goto + landing refinement**
  (`goto_in_progress_`, same pattern as `parking_`/`homing_`), never a timed
  hold: the old 3 s timed slew window expired during a slow refine iteration
  (axis stop-waits take seconds), Slewing flickered false, ConformU started
  its pulse test, and the next refinement goto dragged the axes back to the
  slew target ("declination axis did not move", phantom RA drift, the
  constant ~79 arcsec sync-return error). Diagnosed by logging every motion
  frame (:G/:I/:J/:K) at WARN and killing ConformU at the first issue -- the
  trace showed three refinement gotos interleaved with the pulse.
  Landing detection follows the same rule since open-astro#715: `wait_for_slew_complete()`
  asks the board on every poll (`get_hardware_slewing_locked(false)`) instead of waiting out
  an 8 s window, so a short goto lands when the board stops. The one window left is
  `SlewToCoordinatesAsync`'s, covering only the gap before its task sets `goto_in_progress_`;
  every exit of that body clears it, the early return of a cancelled body included (a
  superseded body leaves it to the operation that replaced it).
- **End the pulse task at every motion boundary** (slews, park, home,
  sync, abort): ConformU's dual-axis pulse test leaves a live pulse
  timer that otherwise fires its stop/step-period restore into the middle of
  the next goto. A CANCELLED or SUPERSEDED pulse task must not touch the
  hardware -- the canceller or the newer command stops or re-commands the
  axes itself, so a path that commands one axis ends only that axis's pulse
  (PulseGuide #620, MoveAxis #630; a no-op `MoveAxis(axis, 0)` ends none) and
  sync stops both axes before `:E`. Only the stop paths (AbortSlew, sync,
  `MoveAxis(axis, 0)`, disconnect) reap with a join; a newer pulse, a moving
  MoveAxis, a slew, Park or FindHome supersedes the pulse without one
  (decision 0006 rule 3, #2263, #2416; see the motion claims bullet below).
  Gate before ending it: a refused slew, MoveAxis or sync changes nothing.
- **Motion claims: `util::MotionOwner` (#2263).** Every motion command claims the axes it moves under
  `mutex_`. `claim_axis_locked()` uses `AxisUpdate` for one-axis exchanges outside a slew. Only a non-zero
  MoveAxis takes a jog claim. Every unlocked stop-wait checks its claim (`claim_lost_locked()`). AbortSlew
  cancels both axes and clears the jogs when both stops succeed. The driver-wide
  `motion_generation_` and its per-axis follow hack (`pulse_owner_gen_`/`pulse_wait_gen_`) are gone: a
  one-axis claim is not lost to a command on the other axis alone (#1706, #2067), and a claim on both axes
  (goto, Park, sync, home, reconnect) or a newer same-axis claim takes it. Inside a slew, Park or FindHome
  (`slew_claim_`, set by `SlewClaimScope` in the slew bodies and the synchronous slew) every claim is a
  both-axes claim that replaces the operation's own, as the old counter did, so the post-slew rate check
  and `slew_running()` keep their meaning; the scope calls `finished()` on every exit, a throw included,
  under the lock hold that clears the Slewing flags, and a refused slot start calls it in
  `start_slew_body()`. The body takes its `StateLock` before that scope exists, so a refused lock would leave the
  claim open; it is not refused today, since a fresh slot thread's lock table is empty, and a cleanup for it must
  store `last_slew_error_` (Slewing raises it) and take its locks through the gate, never `mutex_` untracked
  (decision 0016 rule 6, #2467). A PulseGuide while `slew_running()` is refused with `InvalidOperation` (a Park
  keeps its earlier `InvalidWhileParked` refusal), and so is one while the driver's own goto or FindHome flags
  are up (`own_slew_in_flight_locked()`), because a jog between `start_goto()`'s or `find_home()`'s unlock and
  the body's first dispatch takes an axis from the slew claim (#2503). Those flags include `restoring_tracking_`,
  so a PulseGuide right after a GOTO is refused with `InvalidOperation` until the post-GOTO tracking restore ends
  (Slewing reads true until then). A PulseGuide on the axis a non-zero
  MoveAxis drives, from its claim (`MotionOwner::JogStart` spans the dispatch stop-wait) until its stop is sent, is
  refused with `InvalidOperation` before anything is sent, and the jog runs on; the other axis is not checked
  (#2503, the maintainer decision of 2026-11-22, as #2467 for SynScan and #2506 for ZWO). A moving MoveAxis supersedes its own axis's pulse
  (`supersede_pulse_locked()`: takes the pulse's state and sequence, `cancel()`s the slot, no join); the
  pulse body checks its sequence under `mutex_` before every exchange and sends that axis nothing more.
  A goto, Park or FindHome supersedes both pulses the same way inside `claim_slew_slot_locked()` (#2416),
  and a PulseGuide the older pulse on its axis (the sequence bump plus a claim on the axis, which ends a
  dispatch stop-wait the old pulse is parked in); a slew start the slot refuses after superseding a pulse
  or a MoveAxis (its time limit is gone, #3903) stops both axes, as for a slew body in flight. `MoveAxis(axis, 0)`, sync, AbortSlew and disconnect still
  cancel and join the pulse. Tests:
  `[motion-owner]`, and `SkyWatcher async - a pulse on the other axis does not supersede a MoveAxis
  stop-wait (#2067)`.
- **AbortSlew must cancel the async slew body** (`slew_.cancel()`; the slot joins
  it when the next body starts or on disconnect) or the landing refinement
  re-slews after the abort. A cancelled body (AbortSlew, disconnect)
  stops the axes if it may have dispatched and its flag is still up; a superseded one never touches them,
  and a Park body that Unpark cancelled sends nothing, also when Unpark's own stop was refused (below).
  AbortSlew owns the end of a Park or FindHome it cancels (#2604, the #2586 decision): it cancels under the
  operation lock, and after its own stops it drops `parking_` and `homing_` with the goto flags, so Slewing
  reads false and SiteLongitude is accepted as soon as it returns. The woken body takes the lock back after
  that, finds its flag down (`abandon_slew_body_locked()`) and sends nothing more; a landing settle wait reads
  nothing after a cancel. An AbortSlew whose stop throws leaves the flag up, and the body still stops the axes,
  but not one that a newer command took meanwhile (`stop_axes_if_cancelled_locked()`, #4018).
  Unpark during a Park cancels the body, sends `:L` to both axes and drops `parking_` in one hold of the operation lock
  (#4018), and it never joins the body. A motion that a client starts after it is accepted and runs to its end;
  `Tracking` then reads false, so a GoTo needs a `Tracking=true` first. Each such Unpark starts the stop check
  (`start_stop_check()`), because the board can refuse a `:L`, or acknowledge it and drive on: `Slewing` reads true
  until both axes have stood still for 0.5 s, so for 0.75 s at least, the check sends the stop again, and `Slewing`
  raises when the stop never verifies. A newer command on one axis takes only that axis from the check, after an
  AbortSlew too (`held_axes_locked()`): the lost stop of the other axis is still sent again, and never to the axis the
  newer command moves. A body cancelled in its settle time ends there too, parks nothing, also after an AbortSlew, and
  does not go on to its own stop of RA. An Unpark with no Park under way sends nothing and leaves Tracking and Slewing
  alone (#4407).
  An AbortSlew or Unpark that lands before the slot has started the body finds none to cancel: a slew, Park or
  FindHome body reads the cancelled claim (`cancel_body_of_stopped_claim_locked()`) or the dropped flag at its entry and
  sends no motion, and stops the axes when AbortSlew's own stop failed (#3921). It reads the cancel count, so a
  `Tracking=true` that took RA from the claim after the AbortSlew does not hide the stop.
  The end of a cancelled goto is logged at DEBUG ("Async slew ended"), a goto that fails at WARN (#4018).
  A goto that fails (a timed-out wait, a refused dispatch, a failed landing), async or
  synchronous, stops both axes before it drops Slewing (open-astro#2407), as a failed Park
  or FindHome does (`fail_async_phase_locked()`). It skips the stop when it was superseded
  or when a newer command (a MoveAxis that commands an axis, AbortSlew, a reconnect) cleared its `slew_error_epoch_`,
  because that command owns the axes. When the board refuses that stop on an axis (#4395, fakes only), Slewing raises
  the failure and the slew flag still drops, Tracking reads false at once and the stop check sends the stop again to
  both axes (`resend_failed_slew_stop_locked()`), exactly as after an AbortSlew that failed to stop a slew. A refused
  start over a motion in flight does the same. The slew flag must not stay up for the axis that may still move: it keeps
  both axes busy, so Tracking holds its value over RA at rest, `Tracking=true` is a no-op and rate writes are only
  stored. A new GoTo is then refused until the client writes `Tracking=true`. No command has the axes while the check
  runs or after it gave up, so `leave_axes_to_client_locked()` drops their commanded rate, and `Tracking=false` stops an
  RA that turns at a speed (#4009), and notes Dec in `dec_survived_` for a Tracking write or `DeclinationRate = 0`
  (#4394). It runs as the check starts (`start_stop_check()` and the check of a relink stop), not only when one gives
  up: a Sync or a PulseGuide takes Dec from the check, and when its own stop is refused too, nothing else would stop
  Dec; and with a rate left, the reported position goes on moving over an axis at rest. An AbortSlew whose two stops
  were answered calls it only when its check gives up or cannot start, so a mount that obeys gets no `:f2` more. The
  next connect still owes the stop. A Park or FindHome body checks no epoch: a MoveAxis is refused while
  parking and takes no slot claim during a FindHome, so it never supersedes either body, and a FindHome's
  failure still stops the axes, drops `homing_` and keeps its error (#2552). The rate-0 MoveAxis on an axis with no jog clears a stored failure but starts
  no epoch, since it commands nothing. Tests: `SkyWatcher async - a goto that fails after RA started
  stops the axes (#2407)` and its timeout and synchronous siblings, and the `(#2552)` cases in
  `test_skywatcher_async_slew_failure.cpp`.
- **The rest of #2407's motion-safety rules** (#2396 AB-4, AB-7, AB-9; all fake-only, no Sky-Watcher hardware):
  - *Relink stop.* A GoTo, Park, FindHome or MoveAxis the driver had under way when the link dropped, or a
    failed disconnect stop (judged on the flags sampled before `cancel_async_tasks()`, since a cancelled body
    clears them), sets `relink_stop_`. A failure stop, cancelled-body stop, Unpark stop or the stop of a
    MoveAxis whose cap could not start that did not reach the board, or an AbortSlew check that ran out of
    stops, is no link loss and sets
    `driver_stop_unverified_` instead (#3072 review). Both survive `reset_runtime_state_locked()`, and the next
    connect stops every axis it finds running, however short the outage, and clears both only once every such stop
    went out (a relink stop that fails stays owed); a disconnect whose two stops are
    acked, an answered AbortSlew, or the stop check once it verifies the stop (#3921), clears both. The stop that a
    MoveAxis cap sends at its time limit has its own record, which an acked stop does not clear
    (`limit_stop_unverified_`, #4408, below). A stop that fails, or
    an axis still running after the 2 s connect budget, is handed to AbortSlew's stop check
    (`relink_stop_unverified_`, #3348): Slewing reads true until it verifies and raises when it does not. The check
    stops both axes, so it does not run beside an axis the window kept running. A GOTO-mode axis found running after a link loss is stopped too: it is never
    tracking. The #521 window (`kRelinkMotionPreserveWindow`) now keeps only a speed-mode axis the driver
    cannot attribute (tracking, most likely); a first connect with no loss stamp still stops nothing.
  - *MoveAxis cap* (#2651). One MoveAxis call keeps its axis running for `move_axis_time_limit()` (#2642: config key `moveAxisTimeLimitSeconds`, 5 to 300 s, default `util::kMaxMoveAxisDuration`, 60 s) at
    most. Each non-zero MoveAxis starts a body in that axis's own slot (`util::MoveAxisCap`, #3304) that waits on the
    task clock until the window the move armed has passed; a new MoveAxis call on the axis, or a
    `MoveAxis(axis, 0)` or AbortSlew that the board answered, ends it, a slew, Park or FindHome cancels it, and a
    disconnect joins it. A stop that failed leaves it running (#3921). It starts before the limit guard, and a cap that
    can neither start nor stop the axis leaves it to that guard (`start_jog_watches()`). A slew, Park or FindHome that
    took over a MoveAxis and then failed, its stop included, hands both axes to the stop check
    (`resend_failed_slew_stop_locked()`, as every such failure does, #4395). On expiry the body runs
    `util::run_motion_deadline()`: `:L` on that axis, verified by its running bit and its own axis angle, up to 3
    stops in all. A verified stop leaves RA's drive off (no tracking restore: the client that owned the jog is gone)
    and Slewing raises why (INFO). A stop that does not verify keeps the axis reading as moving
    and stores the failure (`util::kStopNotVerifiedText` after 3 stops) for Slewing at WARN.
    *The owed stop* (#4408). Each `:L` of the cap to its own axis, after a MoveAxis or a pulse that could not stop
    (#4328), records that axis in `limit_stop_unverified_` (one to a leftover GOTO axis does not), because the board can
    answer that stop and the next one and turn on. The next connect then stops what it finds running, as for
    `driver_stop_unverified_`. Only the axis read at rest ends the record: by the cap's check, by the stop check, by the
    stop of a `MoveAxis(axis, 0)`, by the stop-and-wait that each start from rest and a Tracking=false or
    DeclinationRate=0 write make (`stop_axis_and_wait_locked()`), by a connect, or by a poll that sampled it after
    the `:L` once the MoveAxis is over. An acked `:K` does not end it, and
    neither does a Disconnect. So a cap stop that the check could not verify is owed after a Disconnect also when the axis
    has come to rest since (a maintainer decision): the next connect stops an axis that turns then, whoever started it.
    A `MoveAxis(axis, 0)` that the board ignores with no cap stop before it owes nothing, and that includes the one the
    motion limits send. Keep the record per axis, and do not set it anywhere but at the `:L` of the cap: with no record
    the #521 window keeps healthy tracking and a Dec offset over a short link loss.
    A start the slot refuses stops the axis just started and MoveAxis throws. Seam:
    `SkyWatcherTelescopeSeams::move_axis_cap_spawn`.
  - *Non-convergence.* A landing still more than `util::kLandingFarMissArcsec` (600") off after the three re-gotos is a
    failed slew (the failure path stops both axes and Slewing raises "did not converge"); a smaller residual
    keeps the old bound. The miss is the distance on the sky (`util::landing_miss_arcsec`, #4147), so a good landing near the
    pole is not a miss. Every re-goto runs `check_target_altitude_locked()` like the first leg.
  - *Time base.* SiteLongitude is refused with InvalidOperation while a GoTo, Park, FindHome or MoveAxis runs
    (`refuse_time_base_write_while_moving_locked()`): it sets the LST the slew aims by. Pulses and tracking do
    not block it. UTCDate is not refused: [decision 0001](../../docs/decisions/0001-skywatcher-pointing-clock.md)
    rule 2 accepts every write on an undisciplined host.
  - *Verified AbortSlew.* After the `:L` pair, `abort_verify_` runs `util::run_verified_stop()` (#2966) on the axes
    that should be at rest (RA unless the abort restored tracking, Dec unless it restarted a DeclinationRate): every
    250 ms it reads their running bits and their axis angles (an axis it does not check reads as pinned). The stop is
    verified when `:f` reads them stopped and two angle reads 500 ms apart agree; a status that reads stopped while
    the angle still moves, or a failed read, is not. A 1 s round that ends unverified sends `:L` to them again, three
    stops in all within 3 s. Not verified by then, Slewing raises `util::kStopNotVerifiedText`, behind the failure of the
    motion that was stopped (#4146), and the next connect owes a stop. The check watches those axes with `motion_owner_.observe()` (a claim that takes nothing, #2263). A
    newer motion command or stop takes its own axis from the check, which sends and reads nothing there and goes on
    for the other axis (#4018); when the check fails after that, it runs once more for the axis that is left. A check
    with no axis left ends, and it never cancels its slot. AbortSlew takes the watch before it turns Tracking on again
    (below), because that waits with the locks free: a command accepted in that wait takes its axis from the check.
    The restore's own claims do not (`AbortClaimScope`), so when the restore fails the check stops what it started.
    With no axis left, AbortSlew starts no check: a newer AbortSlew may run its own on the same slot.
    The rig's MC 3.47 board ramps down on `:L` exactly as on `:K`, over ~0.6 s from 1 deg/s and longer from goto
    speed (measured 2026-11-29, `FakeMountProfile::rig_mc347()`); a braking axis gets `:L` again at a round's end,
    which leaves its ramp running. Until #2966 the driver had its own loop that sent no stop to a braking axis and
    took a stopped status alone as verified. AbortSlew reads
    both statuses right after its stops: an axis that should be at rest and still runs sets
    `abort_braking_watch_` (the watch of the axes that still run), and Slewing reads true until the check ends or
    newer motion commands or stops have reached all of them, so a client never reads a stopped mount that is still moving. A
    board that stops at once reads stopped there, and Slewing is false as AbortSlew returns, as before.
    AbortSlew turns Tracking back on when it was on before, except after a Park or FindHome (#3749, ITelescopeV4: an
    equatorial slew starts and ends with Tracking on). The restore waits for RA to stop with `mutex_` released, so
    `abort_restoring_tracking_` holds Slewing true until AbortSlew returns: a braking RA axis is never read as stopped.
    A cancelled goto body that wakes in that wait clears the slew flags, so the restore has its own flag.
  - *GoTo deadline* (#2699). A GoTo leg still running 180 s after it started (`wait_for_slew_complete()`'s
    `SlewTimedOut`; the deadline is unchanged, not `util::slew_time_budget()`'s 300 s) is stopped with the `:L` pair
    as before, and an answered pair then gets the same check (`start_stop_check()`, on the async body and
    the blocking SlewToCoordinates alike): Slewing holds true through `abort_braking_watch_` until the axes read
    stopped and still, and one that never verifies leaves `util::kStopNotVerifiedText`. The async body's failure text
    stays on Slewing while the check runs. The count-frame FindHome's GOTO (no home sensors) past the same 180 s goes
    through `fail_phase_at_deadline_locked()`, as the Park deadline does.
  - Tests: the `[goto-safety]` cases in `test_skywatcher_async.cpp`, `test_skywatcher_async_slew_failure.cpp`
    and `test_skywatcher_serial.cpp` (fake knobs `ignore_instant_stops()` and `reject_ramped_stops()`; the
    owed-stop cases pause the status poll where its Slewing frame would also mark a driver motion).
- **Slew, goto, Park and FindHome bodies run in one `util::AsyncOperation` slot
  (`slew_`); each axis's `MoveAxis(axis, 0)` stop-completion body has its own
  (`stop_ops_[axis]`) with its own `OperationGeneration`** (decision 0006). Rules:
  - A start does not wait for the body it replaces, so every initiator CLAIMS the
    slot under `mutex_` first (`claim_slew_slot_locked()`: bump the slot generation
    and claim both axes, clear `parking_`/`homing_`), then sets its flags, then
    calls `start_slew_body()` WITHOUT `mutex_`. A replaced body is Superseded: it
    checks `owns_slew_state_locked(ctx)` under `mutex_` before touching a flag or
    the axes. `MoveAxis` moves `jog_serial_[axis]` on under `mutex_` the same way (`take_over_axis_locked()`);
    only the stop slot's own start bumps `stop_generation_[axis]`, with no driver lock held.
  - The four goto initiators (`SlewToCoordinates[Async]`, `SlewToTarget[Async]`)
    share one start path, `start_goto()`, which is also where the #436 altitude
    check runs; Park and FindHome claim the slot themselves and are exempt.
  - A stop on one axis must not supersede the other axis's stop body, hence one
    generation per axis (the same-axis refinement near the stop body's tail stays
    on the stop's motion claim). Test: `SkyWatcher slot - a stop on one axis does not
    supersede the other axis's stop body`.
  - Waits inside a body go through `BodyScope`'s thread-local context
    (`body_sleep()`, `body_stopped()`), so the helpers shared with the synchronous
    `SlewToCoordinates` (which has no body) behave the same on both.
  - `last_slew_error_` stays a driver member, not the slot's `last_failure()`:
    AbortSlew, MoveAxis and a reconnect must clear it without starting a body.
    Park and FindHome failures persist through `Slewing` (open-astro#631; see
    [decision 0006](../../docs/decisions/0006-async-operation-ownership.md)).
  - No body calls `start()` or `cancel_all_and_join()` on its own slot (a park
    tail that "restarts tracking" through a slot call would join itself or wait out
    `kStaleReapTimeout`); use `cancel()` or `ctx.stop_reason()`. `start()` and
    `cancel_all_and_join()` run without `mutex_`; `cancel()` may run with it.
  - `start()` raises `AlpacaException` when the stale bound does not clear
    (`InvalidOperation`) or the OS refuses a thread (`DriverException`); both change
    nothing in the slot, and the initiator rolls its published flags back. When the claim had replaced a
    body in flight, that body skips its stop, so the refusal also stops both axes
    and publishes the AbortSlew state (`tracking_` and the tracking restore
    cleared); a refusal that replaced nothing cancels nothing.
- Debug technique: a watchdog loop that `pkill`s ConformU at the FIRST logged
  issue preserves the exact journal window and stops the mount from grinding
  through a failed run.
- The shipped images log at WARNING: `ALPACA_LOG_INFO` never reaches
  journalctl on the test rigs -- temporary debug instrumentation must log at
  WARN or it silently vanishes.
- **CM4 `ondemand` CPU governor causes ~100 ms single-member FAST blips**
  early in ConformU runs (first request burst pays the clock ramp; even the
  I/O-free EquatorialSystem getter blipped). Three consecutive runs each had
  exactly one such blip until the governor was pinned to `performance` --
  then 0 timing violations. Same class as the RK3568's `interactive`
  governor (that image got `openastro-cpufreq.service`); consider the same
  for the CM4 image. Not Wi-Fi: power save was off and the BSSID pinned.
- **Wi-Fi UDP field lessons** (Wave AP + SBC): (1) a single-radio SBC running hotspot
  (`ap0`) + client (`wlan0`) dual-role flaps the link — disable the hotspot while the
  mount Wi-Fi is in use (and beware hotspot subnets clashing with the mount's
  192.168.4.x); (2) an AP rejoin can change the local address, invalidating a
  `connect()`ed datagram socket (`ENETUNREACH`) — the wrapper rebuilds the socket and
  resends once, the resync probe of a dirty link included; a rebuild that finds no route leaves no socket, and each
  later attempt tries it again first, so a stop goes out once the route is back, with no Connect (#3903); (3) retransmit duplicates cause reply mis-pairing — defenses are
  drain-before-send, a settle drain after any timeout, and per-command expected reply
  length validation; (4) run ConformU on the SBC itself (localhost), not across the LAN —
  VM-to-SBC jitter alone produces FAST-target (0.1 s) violations.
- **The serial fd is kept NON-blocking and every read AND write is `poll()`-bounded**
  (`skywatcher_protocol_wrapper.cpp`): some USB CDC-ACM virtual COM ports (the STM32 VCP
  class these boards expose) do not honour `VMIN`/`VTIME`, so a blocking `read()` on a board
  that has gone quiet parks forever in `n_tty_read` and wedges the whole driver (every worker
  blocks behind the one holding `io_mutex_`). So `connect_serial()` calls `util::set_nonblocking()`
  (NOT `clear_nonblocking`), `settle_serial`/`exchange_serial` gate each read on
  `poll(POLLIN)` within the command budget, and frame sends use a `poll(POLLOUT)`-bounded
  write (`write_all_bounded`) rather than `util::write_all` — which only retries `EAGAIN`
  after a partial write and would fail a frame fast once the fd is non-blocking. This is the
  shape every serial driver has followed since #1202 (`util::SerialLink`, the shared rule in
  `.github/instructions/serial-autodetect.instructions.md`); do not revert it. The port is opened
  through `SerialLink`, which also holds the registry claim and `TIOCEXCL`; this driver keeps its own
  poll-bounded read/write loops because they are the path through the `serial_read_`/`serial_write_`
  test seams. Regression tests (`test_skywatcher_serial.cpp`): a muted board times out
  within the command budget (catches a revert of the read `poll()`), and a write seam that
  reports `EAGAIN` is waited out (catches a revert of the bounded write). The auto-detect
  probe follows the same rule: `probe_skywatcher_port` and the SynScan echo guard it runs at
  115200 (`util::exchange_synscan_echo_on_fd`) keep a non-blocking fd and gate each read on
  `poll(POLLIN)`; the `[skywatcher][serial][probe]` cases whose fake board forces
  `VMIN=1`/`VTIME=0` (`set_reads_ignore_vtime`) fail when either goes back to the old
  VTIME-only read loop.
- **Disconnect all stray Alpaca clients before a ConformU run**: the per-client Connected
  registry keeps the device physically connected for other ClientIDs, so leftover test
  sessions carry state (targets, tracking) into ConformU's "first time use" checks.
- Deploy note: the systemd service executes `/usr/bin/alpacabridge` — install the built
  `alpacahttp_server` there (NOT `/usr/local/bin/`), and verify with
  `md5sum /usr/bin/alpacabridge` after restart; a wedged park/slew thread can hang
  `systemctl stop` (use `systemctl kill -s SIGKILL`).

#### EQ-class Synta boards (EQM-35 Pro and relatives) — 2026-09-06

The `:` command set is identical on classic Synta EQ mounts, so the Wave driver drives
them unchanged. What differs is the transport and the identity, and both bit us:

- **Baud is NOT irrelevant off the Wave.** The Wave's USB port is STM32 CDC-ACM, where
  the baud setting is ignored. Synta EQ boards reached over the mount's own USB port or
  an EQDIR cable are real UART bridges: the **EQM-35 Pro's built-in port is a soldered
  Prolific PL2303 (067b:23a3, "ATEN Serial Bridge") at 115200**, and a 9600-only scan
  finds nothing at all. Enumeration probes 9600 then 115200; the probe's winning baud
  MUST be carried into `ConnectionInfo` (auto-detect used to drop it, so a board found
  at 115200 was reopened at 9600 and every command timed out).
- **`":e"` byte 3 is the MOUNT CODE, not a firmware patch level.** Layout is
  `<fw major><fw minor><mount code>`, matching INDI `skywatcherAPI.cpp`. The Wave's
  `=033A44` is firmware 3.58 + code 0x44 (WAVE_100I), never "3.58.68". EQM-35 Pro:
  `=032732` -> firmware 3.39, code **0x32**, a code in neither INDI's `MountType` enum
  nor Sky-Watcher's published SynScan model list. Cross-confirmed: the SynScan handset
  on the same mount reports model id 50 (= 0x32) from its own `m` command, so
  `synscan_model_id_to_name` gained `case 50` too.
- **Feature word tells you which mount you are on.** `":q"` with data 0x000001 succeeds
  on EQ boards — it does not throw — the home-index bit is simply absent. EQM-35 Pro
  returns **0x7000** (POLAR_LED | COMMON_SLEW_START | HALF_CURRENT_TRACKING); the Wave
  returns 0x100C (POLAR_LED | IS_AZEQ | HOME_INDEXER). Flags follow EQMod's set. Gate
  AutoHome on the 0x04 bit, never on `":q"` failing: an EQM-35 takes the count-frame
  `FindHome` fallback, and running the sensor hunt on a mount with no index sensors
  would drive the axes looking for an edge that never arrives.
- The three presets are `FakeMountProfile::wave_100i()` / `eqm35_pro()` / `eq_al55i()` (in
  `fake_skywatcher_board.h`), so fake-board tests run against real captured geometry. The `[eqm35]`
  cases run the EQM-35 Pro over a pty at 115200 (`FakeSkyWatcherSerialBoard`, which takes the same
  `FakeTaskClock` as the UDP `FakeSkyWatcherMount`); the Wave and EQ-AL55i cases stay on UDP.
- **Hardware bring-up, EQM-35 Pro over the mount's built-in USB, 2026-09-06** (Raspberry
  Pi 3B, Debian 13 arm64, direct USB-A-to-B, no handset in the chain): auto-detect found
  it unaided -- `Found Sky-Watcher EQM-35 Pro on /dev/ttyUSB0 (MC firmware 3.39, 115200
  baud)` -- and `Name` reported "Sky-Watcher EQM-35 Pro", firmware "3.39". CCDciel
  connected over Alpaca with zero driver warnings. Further bring-up notes (pointing math,
  MoveAxis semantics, tracking-rate measurement, the southern-hemisphere fixes) are
  recorded against those fixes elsewhere in this section.
- **SynScan hand controller in "PC Direct Mode" reaches this driver unchanged, 2026-09-10**
  (open-astro#275; EQM-35 Pro, SynScan V4 handset, Raspberry Pi 3B). The handset's menu
  setting switches its own USB port from the SynScan command set to the raw motor-controller
  protocol, so a `skywatcher` serial device pointed at the *handset's* port (9600 baud — PC
  Direct Mode keeps the PC-facing rate) connects exactly like the board's own port: identity
  `EQM-35 Pro (mount code 50), firmware 3.39`, Declination bit-identical to the direct port
  (so `:a`/`:b`/`:g` geometry relays intact), `PulseGuide` N/S +11.25" and back to the same
  count. The #242 echo guard steps aside by itself — a handset in this mode no longer answers
  the SynScan echo — and the SynScan driver's scan then finds nothing on that port, which is
  correct. Caveat: command latency through the 9600-baud relay is higher and more variable
  than the board's own port; open-loop `MoveAxis` legs of ±2 deg/s for 1 s netted ~7 arcmin
  instead of ~2 arcsec. Driver-timed motion is unaffected. Prefer the mount's own USB port
  or an EQDIR cable where available; PC Direct Mode is a working no-extra-hardware fallback
  for classic mounts that have neither (the #230 audience). Docs line for
  `SUPPORTED-DRIVERS.md` lands with the post-ConformU direct-driver docs PR.
- **EQM-35 Pro over an EQDIR cable (FTDI FT232R), 2026-09-21** (Raspberry Pi 3 Model B, Debian 13
  arm64, no handset in the chain): the cable enumerates as `usb-FTDI_FT232R_USB_UART_<serial>-if00-port0`
  (`/dev/ttyUSB0`) and, unlike the mount's built-in Prolific port, answers at **9600 baud**. Auto-detect
  found it unaided in 27 ms -- `Found Sky-Watcher EQM-35 Pro on /dev/ttyUSB0 (MC firmware 3.39, 9600
  baud)` -- with the same identity as over the built-in port (`EQM-35 Pro (mount code 50), firmware
  3.39`). With an explicit `connectionType: serial`, `baudRate: 9600`: `FindHome`, a 30 s slew to
  RA 17.249 h / Dec +60 deg, and `FindHome` back returned both axes to the exact home count
  (`:j1`/`:j2` = `=000080` before and after), and one session of 7146 motor-controller transactions
  logged no serial timeout, checksum or EIO error. The TRACE log spaces back-to-back commands about
  16 ms apart at 9600 baud, against about 2 ms over the built-in port at 115200. Two limits on
  what this proves: the EQM-35 has no HOME_INDEXER bit (feature word 0x7000), so that `FindHome`
  exercised the count-frame goto fallback, not home-sensor AutoHome; and open-loop `MoveAxis`
  timing was not measured over EQDIR, so the PC Direct Mode latency caveat above is neither
  confirmed nor ruled out for this path.

#### Goto landing, tracking restart and the dev-VM clock (EQM-35 Pro) — 2026-09-12

Full ConformU on the EQM-35 Pro over USB, in a Lima Debian 13 arm64 VM on an Apple Silicon Mac
with the mount's USB-serial bridge passed through by VirtualHere. Five full runs; each finding
below was one of them.

- **The controller's stopped flag is not the end of a goto.** After a 6 h slew and three landing
  refinements, the last refinement's landing read 11 counts short of its `:S` target while `:f`
  already said stopped; every clean landing in the same log read exactly on target. The tracking
  restart (`:K1 :G111 :I1 :J1`, sidereal period written and read back correctly) sent 7 ms later
  left the RA axis running at ~2x sidereal for the rest of the session (raw `:j1`: 1251 counts in
  the 6 s of a Dec-only pulse, 9716 counts in the 47 s to FindHome). ConformU saw it as
  `PulseGuide +9.0 North` "East-West movement outside tolerance, RA change -5.68 s". Not
  reproducible on demand (five targeted attempts incl. the identical slew shape). Driver now: a
  slew is complete only when the axis reads stopped AND two `:j` reads 60 ms apart agree
  (`wait_axis_stationary_locked`, also between refinement gotos); `Slewing` stays true until
  tracking is restarted; the restart is rate-checked over 300 ms and redone once with a WARN
  ("Post-slew tracking restart: RA axis running at N counts/s") if off by >25%. The check is
  skipped, with an INFO naming the count, when the window cannot accumulate 4 counts: ":j" is
  whole counts and both reads truncate, so below that every possible reading lands outside the
  tolerance and the check would condemn a healthy axis (an effective RA rate near zero, e.g.
  RightAscensionRate ~0.9 nearly cancelling sidereal, is the way in). Grep for that WARN if a
  2x ever recurs, and for "rate check skipped" if a slew was never verified: **every exit that
  does not complete a measurement logs that phrase** -- the entry guards (a zero effective
  rate is below the resolution floor), both `sleep_unlocked()` supersession exits, the three exits inside the
  attempt-0 recovery (the stop-wait losing the axis, tracking going off while it settled, and the
  restart itself throwing), and the two catch blocks (a position read throwing mid-window, and
  the caller's catch around the whole check, which fires when `stop_axis_and_wait_locked()`
  throws inside the recovery; a `check_connected()` throw out of the sample sleep lands in the
  position-read catch). Review of this branch found three of those silent, including one that fires
  with the RA axis already stopped by the check's own stop, and a second review found the three
  exception paths silent too. A check that RAN and found the rate correct logs
  nothing -- that is the ordinary case, once per goto, and the grep is for slews that were
  never verified, not for slews that passed. Power was a suspect (mount fed from an SVBONY SV241's 12 V rail; the
  event followed a 26 s full-speed slew) but was not proven.
- **A retry loop whose supersession test compares against a generation captured before the loop
  can only ever run once.** Review of the branch above: the rate check's second sample was
  unreachable, because the attempt-0 recovery is itself a motion command (its own
  generation bump, then `bump_motion_generation_locked(kAxisRa)`, and `start_speed_motion_locked()` bumped it again; since #2263 both are motion claims), so attempt 1's first
  re-lock read the check's OWN restart as another command's supersession and returned. The
  "restart did not correct it" WARN could never be emitted, and a restart that also latched wrong
  ran at the wrong rate in silence -- the exact failure the check exists to surface. Fixed by
  re-seeding the entry generation from the recovery's own restart. **Rule:** whenever a loop both
  issues a motion command and guards itself with "has the generation moved", the guard's baseline
  has to be re-established after each of the loop's own commands, or every iteration after the
  first is dead code. The tell is a `const` generation captured outside the loop. Pinned by a
  case arming two bad latches instead of one (`restart_tracking_at_wrong_rate(1, 2)`) and
  asserting the second-attempt WARN.
- **One flag cannot answer two questions, and "Slewing" is not "the axes are busy".** Holding
  `goto_in_progress_` across the post-slew restore was the right fix for the Slewing half (a
  client must not fire motion into the restart window) and a regression for the other: that
  same flag feeds `axes_busy_locked()`, which the rate setters read as "a goto owns the axes,
  its restore will re-apply this when it releases them". The restore had already run. A
  `RightAscensionRate` write landing in the window returned 200, read back the new value, and
  was never driven. Fixed with a second flag, `restoring_tracking_`, that
  `get_slewing_locked()` consults and `axes_busy_locked()` does not. **Rule:** before widening
  the span of a state flag, list every predicate that reads it and check each one still wants
  the wider span. Here `get_slewing_locked()` did, `axes_busy_locked()` did not, and the
  duty-cycle worker's start gate did -- so it names the new flag explicitly, because a burst
  in that window would claim RA (then: bump `motion_generation_`) under the rate check's supersession guard and
  make it skip. Same family as the per-axis `axes_busy_locked()` finding in #432: a predicate
  that bundles several questions eventually gets asked the one it answers wrongly.
- **A measured estimate needs a test that the estimate MOVES, not that it helps.** The
  constants-to-EMA change (`goto_overhead_seconds_`, `resume_latency_seconds_`) shipped with
  nothing pinning it: delete both update blocks, re-seed from the constants, suite still green.
  The estimates are private, so the observable is the thing they steer -- the RA landing
  residual, which is pure aim-ahead error since Dec has no time term and lands exactly on
  target every slew. Over five identical slews the residual spread is ~9.3 arcsec measured and
  ~0.13 arcsec frozen, stable to +/-0.1 across runs; the case asserts a 2 arcsec floor.
  **And the seam disagrees with the hardware about which is better**: on the loopback fake the
  frozen constants land at about -0.8 arcsec and the measured EMAs at -3 to -13, because the
  fake's goto and restart timing is not the real MC's (the EQM-35 measures ~0.26 s for a
  259-count refinement goto and ~0.2 s landing-to-`:J1`, which is why the Wave 100i constants
  were wrong there; an earlier "~3 s floor" explanation for the gap was wrong and is dropped,
  and the loopback fake has not been shown to reproduce the real timing). So the test pins that
  the aim-ahead is driven by something that moves, and says in its own comment that the
  evidence measuring HELPS is the hardware ConformU run, not the fake. **Rule:** when a fake
  cannot reproduce the quantity a change was made for, pin the mechanism and name the real
  evidence in the test, rather than asserting an improvement the fake will contradict.
- **Test seams have to model the failure, not a nearby one.** The landing-settle wait
  (`wait_axis_stationary_locked`) shipped with nothing in the suite failing without it, and the
  ramped-`:K` seam that looked like it should cover it could not: a ramped stop keeps `:f`
  RUNNING for the whole ramp, which the ordinary stop-wait already handles, so the stationary
  check had no window left to close. The real window is the one the hardware showed -- `:f`
  clearing while the last counts still arrive -- and it needed its own seam (`land_short_by()`:
  report the landing stopped N counts short, then creep the remainder in). Goto counts could not
  be the signal either (when this case was written, `refine_goto_landing()` burned all three
  iterations on this fake whether or not a landing coasted; since #1019 a plain landing takes one
  goto and a coasting one four, but the WARN stays the sharper signal), nor wall-clock timing (the tracking restore sits between the landing
  and `Slewing` clearing, as the old 3 s timed window also did before #715). What works: coast for
  longer than `kLandingSettleTimeout` and assert the check's own give-up WARN, a string nothing
  else emits. **Rule:** before claiming a change is covered, delete it and run the suite; if it
  stays green, the seam models the wrong failure.
- **Goto aim-ahead constants are rig-specific: measure them.** `kGotoRampSeconds` (2.5 s) and
  `kTrackingResumeSeconds` (0.7 s) were tuned on the Wave 100i. On the EQM-35 the landing-to-`:J1`
  restart takes ~0.2 s and a 259-count refinement goto only ~0.26 s (measured on the rig,
  open-astro#1025; an earlier ~3.1 s figure for a 350-count goto was wrong). A 20 deg goto whose
  estimate ran 1.2 s long read as 6 arcsec off at the deadband check and resumed tracking 1.03 s
  ahead of the sky (`SyncToCoordinates` "15.4 arc seconds away", exactly 1.03 s of RA). Fixing only
  the restart latency made every refinement land ~0.6 s off (`SlewToCoordinates` "10.8 arc seconds
  away"). Both are now EMAs measured per goto (`goto_overhead_seconds_`, `resume_latency_seconds_`),
  seeded from the constants so the first goto of a session is unchanged on every mount; the
  refinement loop remains the safety net.
- **Run chrony on the machine running ConformU. A stepped clock is an RA error.** RA = LST - HA
  with LST from the host clock. Lima's host agent steps the guest clock by ~100 ms whenever the
  drift passes its threshold (every 2-3 min at the ~500 ppm a vz guest drifts; no knob in Lima
  2.2.0), and `systemd-timesyncd` does not correct frequency. Every 10 s rate-offset measurement
  or Dec pulse that spans a step fails by exactly 0.1 s of RA: `RightAscensionRate Write`
  -0.0136 vs -0.0033 s/s (twice, at different hour angles), `PulseGuide +3.0 South` 0.10 s
  east-west; the raw RA counts were exactly sidereal both times and the step timestamps in
  `~/.lima/<vm>/ha.stderr.log` ("guest clock adjusted") sat inside each measurement window.
  `apt install chrony` (fast poll: `minpoll 3 maxpoll 5`, one `chronyc makestep`) holds the drift
  at ~65 ms with no steps; the passing run had none. `/conformu` Step 2f2 now requires chrony.
- **ConformU's `-9.0 / +9.0 / -3.0 / +3.0` test labels are hour angles.** The extended
  rate-offset and pulse-guide tests slew to HA -9, +9, -3 and +3 h and repeat each measurement
  there; a failure at one label and not another is position/timing-dependent, not a sign flip.
- **VirtualHere for the USB pass-through** (Lima vz has none): the free server refuses `USE`
  from a client started with `-n` ("running as a service"); run `vhclientarm64` without `-n`.
  The client needs `vhci-hcd`, which Debian's `cloud` kernel lacks -- install `linux-image-arm64`.

#### Alignment with upstream issue #230 (EQMOD-style direct motor-controller support)

open-astro/AlpacaBridge#230, filed by the maintainer, asks for exactly the work in this
section: generalizing the Wave driver to classic Sky-Watcher/Orion EQ mounts (HEQ5, EQ6,
EQ6-R, AZ-EQ6, EQ5 Pro, etc.) via EQDIR cable, with no hand controller in the loop. Status
against its checklist, 2026-09-06:

- [x] Model/feature detection via `:e`/`:q` — done (mount-code table, feature-word gating).
- [ ] Board-capability gating for PPEC, dual-encoder, WiFi, and the polar-scope LED per the
  issue's list — only the home-index bit (`0x04`) is actually consulted so far.
- [x] CPR/high-speed-ratio/timer-freq read from the board, not hardcoded for Wave —
  confirmed: EQM-35 Pro geometry (CPR 9,216,000, timer 16 MHz) differs from the Wave
  (4,147,200 / 14 MHz) and the SAME driver code tracked correctly on it (0.99995x
  sidereal), so this was already correct, just unverified until now.
- [x] High/low speed mode switch threshold — already board-generic:
  `kFastModeThresholdDegPerSec = 128.0 * kSiderealDegPerSec`, derived from the MC
  protocol's universal 128x switchover, not a Wave-specific constant.
- [x] AutoHome/FindHome gracefully disabled without home-index sensors — hardware
  verified: the EQM-35's `0x7000` feature word has no `HOME_INDEXER` bit, and `FindHome`
  correctly takes the count-frame goto fallback rather than hunting a sensor that
  doesn't exist.
- [x] Naming/config: model auto-detected under the existing `vendor: skywatcher` key
  (no separate `eqmod` alias needed) — done, `get_name()` reports the real model.
- [x] **Auto-detect distinguishing an EQDIR cable from other vendors' PL2303/CH340/FTDI
  devices** — was a real gap: the enumeration scan and `connect_serial()` did not use
  `alpacacore/util/serial_port_registry.h` (the cross-vendor in-use registry originally
  built for WandererAstro, explicitly designed to generalize "across wrappers"). Fixed:
  both scan loops skip a port another connected device holds open, `probe_skywatcher_port`
  re-checks after `open()` for the TOCTOU window, and `connect_serial()` claims the port
  in the registry BEFORE opening it and releases it in `disconnect_locked()`. Since #1202
  every serial wrapper does this through `util::SerialLink`, and the probe holds a Probe
  claim for its whole duration, which closes the TOCTOU window the post-`open()` re-check
  only narrowed. Since #3582 the scan is `util::scan_serial_ports()`.
- [x] Pier side / meridian handling for GEMs in the southern hemisphere — open-astro#261.
  Audit (2026-09-09, no hardware): unlike the RA/Dec direction bugs above, the branch that
  drives `SideOfPier`/`DestinationSideOfPier` is chosen purely from the sign of hour angle
  in `ra_dec_to_axis_degrees_locked()`. Since #432 that function consults
  `hemisphere_south_locked()` twice -- `sky_sign` multiplies both `dec_mech` (the a2
  magnitude) and the `a1` term -- but still never for which branch is picked or which
  side it is labelled, which is the half this audit rests on. (Superseded in part by
  #458: the branch is now `k * side`, and `k = s * eps` does consult the hemisphere on a
  board with a measured sense; the side label is still the sign of HA alone, so the
  flip contract below is unchanged.)
  So the reported side already follows the hour-angle sign in both hemispheres by construction
  (the OnStep driver now reports its mount's own side instead, because OnStepX keeps its side
  past the meridian, #2179), and
  a loopback or ConformU check can only confirm that self-consistency — it cannot tell whether
  the "pierEast" branch is the true physical east side below the equator, because there is no
  internal contradiction to expose (whichever side the code calls pierEast, it consistently
  slews to and reports that side). Loopback regressions asserting the flip contract on the
  EQM-35 Pro and Wave profiles are in `test_skywatcher_async.cpp` ("Pier side across the
  meridian"). **Plate-solved on the rig 2026-09-24** (EQM-35 Pro at a southern site, TRACE log): gotos
  across the meridian and back, with the board's `:j` counts at every exposure. Every landing's
  dec branch was on the side of the meridian the solved hour angle puts it: `a2 < 0` for the
  east-side (HA < 0) targets IC 5148 and a Capricornus field, `a2 >= 0` for every west one, with
  `SideOfPier` reading 1 after the flip. A flip and flip back returned M7 to within 82 arcsec.
  Pinned as sky truth in `test_skywatcher_pointing.cpp` ("measured axes agree with the
  plate-solved sky across a flip, south").
- [x] `SyncToCoordinates` single-point offset sync model — exercised 2026-09-24 with plate
  solves: each sync was a pair of `:E` register writes with no motion, and later gotos on the
  sync's side of the meridian landed 0.2-0.7 deg from the sky. Across the meridian the error
  was 1.4-2.3 deg in Dec, which a single-point offset cannot remove: the mount's own dec zero
  and cone errors change sign with the pier side (see the absolute-pointing bullet below).
- [ ] Park/unpark weights-down convention — not specifically re-verified on a classic
  board this session (uses the same `kHomeCounts` convention as the Wave; untested here).
- [ ] ConformU 4.5.x on a classic mount — blocked on Pi 5 hardware availability; not the
  EQM-35 specifically, but the issue's ask applies equally.
- [x] Fake mount test double extended with a classic-board profile: `FakeMountProfile::eqm35_pro()`
  in `AlpacaCore/tests/fake_skywatcher_board.h` is a REAL EQM-35 Pro capture (its built-in PL2303
  port answers only at 115200), used by the `[eqm35]`-tagged cases in
  `AlpacaCore/tests/test_skywatcher_async.cpp` and `test_skywatcher_pointing.cpp`, which run
  over the serial fake at 115200 (open-astro#604; one case severs the link mid-goto): identity from the mount code, the count-frame
  FindHome fallback, the board's own sidereal period, and the `[hemisphere]` southern-hemisphere
  regressions that depend on its geometry and feature word (one `[eqm35]` case uses the Wave
  profile as the control). Counts are deliberately not stated here; grep the tag.
- [ ] A second classic-board profile (HEQ5 PRO / EQ6, 9600 baud over an EQDIR cable, older
  firmware string) — deliberately NOT added with invented numbers: fabricating a plausible
  profile without hardware to source it from would misrepresent guessed values as measured
  ones. HEQ5 PRO and EQ6 hardware is on hand via the `synscan` (hand-controller) driver
  validation (#7, #29); capture an actual reading from it over an EQDIR cable when available.
#### KNOWN BUG (FIXED): superseded MoveAxis stop task strands `Slewing` and kills tracking

Found on an EQM-35 Pro 2026-09-06, but **not hemisphere- or model-specific — the Wave
100i is equally affected.** Not caused by the southern-hemisphere RA fix; that change
only altered a rate sign and does not touch this machinery.

**Symptom.** After a sequence of `MoveAxis` presses, the driver reports `Slewing = true`
indefinitely while the axis is demonstrably stopped (`":f1"` running bit clear, `":j1"`
counts frozen), AND tracking is never restarted even though `Tracking` still reports
true. The mount sits motionless claiming to be both tracking and slewing. Reported RA
then drifts at 1.0x sidereal — the signature of a stationary mount — instead of holding.

This is the dangerous shape: a sequencer that waits for `Slewing` to clear before
exposing hangs forever, and one that does not wait images on an untracked mount.

**Mechanism.** (As the code stood then.) `move_axis()` used a SINGLE shared stop thread
for both axes. When a new stop superseded a pending one, the old task was cancelled
and returned early from its wait — before
reaching `manual_axis_slewing_[axis] = false` and the restore-tracking tail. Its axis's
flag is stranded set, and `get_hardware_slewing_locked()` returns true forever because
it ORs both `manual_axis_slewing_` entries.

**Reproduction.** Drive MoveAxis on alternating axes with stops close together — CCDciel
issues MoveAxis pairs ~44 ms apart on button release (observed in the journal), which is
enough for the second stop to cancel the first axis's task. N, S, E, W in sequence
reproduced it reliably.

**Recovery (user-level).** `PUT moveaxis Axis=<n> Rate=0` on the stranded axis clears the
flag and restores tracking, because a stop on an axis whose flag is set spawns a fresh
task that runs to completion.

**Fix (done).** The stop task became per-axis, and is now one `util::AsyncOperation`
slot per axis (`stop_ops_[axis]`, each with its own generation), so a start only ever
replaces a prior body for the SAME axis. A new loopback regression reproduces the exact scenario (RA stop
dispatched, Dec stop dispatched while RA's stop task is still mid-ramp) and asserts
`Slewing` clears promptly. The generation guard
(`motion_generation_ == stop_task_generation`) is unchanged and still gates the
tracking-restore tail — which is exactly what exposed the SECOND bug below. (Since #2263 the
guard is the stop's own one-axis motion claim, `claim_lost_locked(stop_task_claim)`.)

#### KNOWN BUG (FIXED): cross-axis `motion_generation_` can block a same-axis tracking restore

Found while writing the regression test for the bug above, on the SAME night
(2026-09-06) — the per-axis stop-task fix is necessary but not sufficient. Not
hemisphere- or model-specific.

**Symptom.** With the per-axis fix in place, `Slewing` now clears correctly after
stopping both axes close together — but the RA axis can still fail to resume tracking
after a `MoveAxis(0, 0)` stop, even though `Tracking` reports true throughout. Caught by
a loopback test asserting `mount.axis_running(1)` becomes true again after the stop
settles: it does not, reliably, when a Dec-axis stop is dispatched while the RA stop
task is still polling.

**Mechanism.** The restore-tracking tail guards itself with
`motion_generation_ == stop_task_generation` — "only restore if nothing newer
superseded this stop." But `motion_generation_` is ONE counter bumped by every motion
command on EITHER axis (see its declaration: "bumped by every motion command"). A Dec
stop dispatched while RA's stop task is polling bumps the shared counter for a reason
that has nothing to do with RA, so the RA task's tail reads a mismatch and silently
skips restoring RA's tracking — even though nothing actually superseded the RA stop
itself (which is correctly detected by the axis's own stop slot, a separate and
correctly-scoped check).

The codebase already has the right idiom for this elsewhere: the duty-cycle worker
(`apply_ra_drive_locked`'s burst path, guarding sub-floor rate duty-cycling) computes a
`same_axis_owner` flag from `goto_in_progress_ || parking_ || homing_ || slewing_cached_
|| manual_axis_slewing_[i] || pulse_axis_active_[channel - 1]` before
trusting a generation mismatch as a real supersession, specifically BECAUSE "the global
generation cannot tell a same-axis supersession from an unrelated other-axis command"
(exact wording from that code's own comment). The MoveAxis stop-task tail does not apply
this idiom and should.

**Fix (done).** Applied option (a): the stop-task restore tail now computes a
channel-scoped `same_axis_owner` (`goto_in_progress_ || parking_ || homing_ ||
slewing_cached_ || manual_axis_slewing_[axis] ||
pulse_axis_active_[channel - 1]`), the exact idiom the duty-cycle worker already uses, and only
treats a `motion_generation_` mismatch as a real supersession when `same_axis_owner`
is true. The historical regression this guards against (PR #216 round-5:
`SetTracking(false)` racing the restore) has two halves. A COMPLETED `SetTracking(false)`
publishes `tracking_ = false` under the SAME `mutex_` this task holds. One still IN FLIGHT
bumps `motion_generation_`, then releases `mutex_` inside `stop_axis_and_wait_locked()` and
assigns `tracking_` only after the wait returns; the restore tail therefore tests
`tracking_effectively_on_locked()` (`tracking_ && tracking_off_pending_ == 0`), not bare
`tracking_`, so it yields instead of making the caller throw `Tracking change superseded by
a concurrent motion command` with the mount left tracking (issue #535, fixed). Gated by
`SkyWatcher async - MoveAxis stop restore yields to a newer tracking command` and the
`[stress]` case `MoveAxis stop racing SetTracking(false)`.
Since #2263 the stop's claim is on its own axis alone, so a command on the other axis no longer takes it;
the `same_axis_owner` refinement stays for a same-axis claim with no owner (a Tracking or rate write).
Extended the regression test from the first bug to assert the RA axis actually resumes
running (not just that `Slewing` clears); confirmed it fails at exactly that assertion
with the fix reverted to the raw equality check, and passes with it restored.

#### KNOWN BUG (FIXED): `axes_busy_locked()` is the wrong question for a per-axis re-apply

Found in review of #432 (2026-09-12), the third instance of the same idiom in this
driver. Not hemisphere-specific in shape, only in trigger.

**Symptom.** `SiteLatitude` written across the equator while a North/South pulse or a
`MoveAxis` on the DECLINATION axis is in flight leaves the RA axis running the old
hemisphere's direction indefinitely -- stars trail at 2x, the #250 signature, with
nothing scheduled to correct it. Under an autoguider this is the common case, not the
corner: roughly half of a session's corrections are declination, and PHD2 holds
`pulse_axis_active_[i]` true for most of every guide cycle.

**Mechanism.** A setter that must re-command an axis skips when the axis is busy, on the
grounds that the busy operation's own restore path re-derives the value. That contract
holds per axis, but the guard asked `axes_busy_locked()`, which is true when EITHER axis
is busy. A declination pulse ends in `stop_axis()`'s final `else` branch -- it stops the
DEC axis and re-applies the DEC offset, and never touches RA. The `MoveAxis` stop task is
the same shape: its restore calls `set_tracking_locked()` only for `channel == kAxisRa`
and `apply_dec_rate_offset_locked()` only for `kAxisDec`. So both the setter and the
in-flight operation skipped RA, each expecting the other to do it.

**Fix (done).** `axis_busy_locked(channel)` is now the primitive -- the same
`goto_in_progress_ || parking_ || homing_ || slewing_cached_ || manual_axis_slewing_[i]
|| pulse_axis_active_[channel - 1]` idiom the duty-cycle worker and the
MoveAxis stop tail already use -- and `axes_busy_locked()` is defined as the OR of the
two, so every existing caller is unchanged. `set_site_latitude()` decides each half
separately: re-apply the RA drive unless RA is busy, re-apply the Dec offset unless Dec
is busy, and skip entirely only when both are. A sub-floor RA rate is pre-armed into
`ra_duty_rate_deg_s_` when RA is busy, the way `set_right_ascension_rate()`'s busy branch
already does, because the duty body resumes from that stored rate and no restore path
re-derives it. Two loopback regressions (`test_skywatcher_async.cpp`) drive the
declination-pulse and declination-`MoveAxis` variants and were confirmed to fail on the
pre-fix setter with the RA axis still counting the old way.

**Rule for the next driver.** Any "skip while busy, the restore path will re-apply"
guard has to name the axis it is talking about, and the reviewer's question is always:
does the operation that owns the busy axis actually re-derive THIS value? A mount-wide
busy flag can only answer that when the operation owns every axis -- a goto, park, home
or slew does; a pulse or a manual nudge does not.

The audit found two more instances, both fixed with it, and it took three review rounds
to find all three -- each fix's own claim of completeness was what exposed the next one.
No hemisphere is involved in either:

- `set_right_ascension_rate()`: a declination operation in flight made the whole-mount
  predicate true and stranded the rate write with nothing scheduled to apply it, so a
  client's `RightAscensionRate` silently did nothing until the next re-apply.
- `set_declination_rate()`, which passes the predicate down as
  `apply_dec_rate_offset_locked(defer_motion=)`: an East/West pulse or an RA `MoveAxis`
  made it true while owning only the RA axis, and the pulse's `stop_axis()` restore
  rewrites the RA step period without ever calling `apply_dec_rate_offset_locked()`, so a
  continuous Dec offset was stranded the same way. Comet or satellite tracking while
  autoguiding is the way in. Only the continuous branch was affected: a sub-floor rate
  recovers on its own through the duty worker's start gate.

A deferral is only safe while the owner's restore is still to run. A pulse runs its restore,
drops the lock and then releases its axis, so a write in that gap was stranded too (#2431):
`release_pulse_locked()` now compares the whole drive with the stored rates under the lock
that releases the axis: for RA the rate and the duty regime (a continuous rate written while a
duty rate is armed arms nothing), for Dec the rate and `dec_offset_running_` (two deferred
writes, A then B then A, clear the flag while the axis runs A). It applies any difference.
The Dec side compares with the rate the restore read before its applier, whose stop-wait drops
the lock, so a write in that wait is applied too. Every pass first checks, under the lock, that
the pulse still owns its axis (its sequence and its stop reason): a MoveAxis that took the pulse
over in the gap owns the stored rate, and the old body sends the axis nothing. A MoveAxis can
also take the axis inside an applier's stop-wait. An applier whose `stop_axis_and_wait_locked()`
returns false then returns before it writes `cmd_axis_rate_deg_s_` (the Dec sub-floor branch,
`apply_ra_drive_locked()`, the duty worker's burst stop): the new owner's rate drives the
dead-reckoned position, and a stale sub-floor rate over it froze the reported position while the
axis slewed. A new owner with a restore must do the same at its release. Tests:
`test_skywatcher_async.cpp`, the #2431 cases about a write between a pulse's restore and its
release, a write in the restore's stop-wait, and a pulse superseded in its release window or in
its release's stop-wait.

Every "skip while busy" guard in this driver now names its axis. When adding a new one,
grep for `axes_busy_locked()` and justify each remaining caller: the legitimate uses are
the ones asking "is the mount doing anything at all", such as the duty worker's
`connected_ && tracking_ && !axes_busy_locked()` start gate. **And do the grep before
writing the claim** -- this section asserted the sweep was complete twice before it was,
and each time the assertion itself was the review finding.

- **Hardware bring-up, EQM-35 Pro over the mount's built-in USB, 2026-09-06** (Raspberry
  Pi 3B, Debian 13 arm64, direct USB-A-to-B, no handset in the chain):
  - Pointing math at a southern site: home points at the SOUTH celestial pole, so
    `dec = -90 + a2`. The session "verified" this against raw counts — reported HA
    matched axis 1 to 0.0004 deg, and alt/az recomputed from the reported RA/Dec matched
    to 4 decimal places. **That was self-consistency only**: the driver reports the model
    it commands, so those checks could not see that the RA-axis/hour-angle relation was
    missing its 6 h home offset and its southern sign (#432, found from a Wave 150i sky
    test in the north). The dec relation was right; the RA relation is now
    `HA = -(a1/15) ± 6` here. Treat every "reported coordinates matched" line in this
    section as a consistency check, not a sky check.
  - `MoveAxis` verified semantically in all four directions, not just for motion:
    each button was checked against the change in REPORTED RA/Dec. N: Dec +15.59
    deg, S: Dec -16.96 deg, E: RA +15.47 deg, W: RA -15.28 deg, zero cross-axis
    coupling in every case. **The two RA rows are stale as reported values**: they were
    read under the pre-#432 model, where `d(HA)/d(a1)` did not flip below the equator.
    The same mechanical button now moves reported RA the other way at this site. What
    the rows still establish is the mechanical fact, which way each button turns which
    axis; only the RA/Dec labels on them changed. At that time `move_axis()` applied NO branch or hemisphere sign
    transform (the rate went straight to `start_speed_motion_locked`; since #297 it
    maps the sky-referenced rate through `sky_move_axis_rate_locked()`), so this is
    also the hardware reference for which way a raw Dec-axis rate moves reported
    Dec below the equator -- the fact the DeclinationRate/PulseGuide fix below
    rests on. Reported coordinates come from the driver's own pointing model; the
    independent sky check (plate solve, 2026-09-24) is below. **Superseded by
    open-astro#297 (CTO decision):** the ASCOM spec leaves the sign of the Rate
    parameter undefined, but clients (NINA) assume sky directions, so `move_axis()`
    now maps its rate through `sky_move_axis_rate_locked()` (positive primary =
    east, positive secondary = north, as `indi-eqmod`). The rows above remain the
    mechanical reference for the raw axis rate underneath.
  - **Tracking rate measured at 0.99995x sidereal over 5 minutes** (-46 ppm,
    -2.5 arcsec/hour, against a +/-31 ppm encoder-quantisation floor), Dec drift
    exactly 0 counts. Ten consecutive 30 s intervals of -3214 counts, +/-1. The
    magnitude stands; the DIRECTION that session settled on (counts up, #250) was
    reversed by #432: below the equator the counts must go down, which is what the
    original code did and what indi-eqmod does. The "2.007x sidereal" that condemned
    it was the reported RA of the old model, not the sky.
  - **Technique worth reusing:** the protocol wrapper does NOT log individual
    commands, so do not plan to read step periods out of the journal. Sample
    `":j1"`/`":j2"` through the Alpaca `commandstring` passthrough instead and
    differentiate — that measures what the mount ACTUALLY does rather than what it
    was told, and needs no rebuild. Expected sidereal counts/s = `CPR * 360.98564736629
    / 86400 / 360` (106.959 on this mount). Make sure nothing else is driving the
    mount while sampling; a manual slew mid-run silently corrupts the result.
  - Note this validates driver -> board -> encoder counts. It validates counts -> SKY
    only if the gear ratio matches what the firmware's `":a"` assumes; a belt/pulley
    mod that changes the reduction would track perfectly in counts and still drift on
    sky. (Confirmed ratio-preserving on this unit.)
  - **Dec-axis direction of `DeclinationRate` / `PulseGuide` North-South below the
    equator: MEASURED on the mount 2026-09-06** (build `d29d650`, Pi-native arm64 build,
    daylight, OTA mounted). Method: `Connected=true`, tracking on at sidereal, Dec axis
    first offset +0.51 deg from home with `MoveAxis` so a2 > 0 -- **do not run this test
    from the home position: at a2 = 0 (Dec -90) reported Dec rises for EITHER mechanical
    direction, so the pass/fail signature is invisible there.** Reported Dec and raw
    `":j2"` counts (via `commandstring`) sampled around each command:
    PulseGuide North 5000 ms -> Dec +37.7" / +268 counts (expected +37.6" / +267 at the
    default 0.5x sidereal guide rate); South -> -37.7" / -268, net 0.
    `DeclinationRate` +5"/s for 60 s -> +302.9" / +2159 counts (expected +300" / +2133,
    the excess is the ~60.7 s wall time); -5"/s -> -299.7" / -2144; rate 0 -> 0 counts of
    drift in 30 s. Both call sites of the KNOWN BUG fix below are confirmed on the a2 > 0
    branch; the a2 < 0 branch rests on the loopback tests only -- see the PENDING BENCH
    TEST below, which reaches it WITHOUT a real meridian flip. Same session: reported RA
    held constant to 1e-5 h over ~90 s of tracking (a self-consistency result only: the
    "RA tracking-direction fix" it was read as confirming is the #250 removal that #432
    reversed),
    and `MoveAxis(Dec, +rate)` again moved reported Dec and the counts up. Mount returned
    to home, tracking off.
  - **Absolute pointing and the southern meridian flip: plate-solved 2026-09-24.** Same
    EQM-35 Pro at a southern site, 5 s frames solved by ASTAP and precessed to date, the service at TRACE
    so every `:S` goto target, `:j` read and `:E` sync is in the log. The driver sent exactly
    its formula's axes on the 12 gotos that have a solve (a2 to 0.000 deg, a1 within the
    seconds between computing and logging the frame), and the board landed on the commanded
    count (spot-checked in the log on two gotos). Against the sky, the plain model is up to 0.43 h and 4.6 deg off; a
    seven-term fit to 15 solved exposures over two power-ons leaves 8 arcmin rms with polar
    1.3 deg, cone 0.8 deg, a hand-homed dec zero 0.8 and 3.3 deg off and an RA zero per
    power-on. Those are this rig's errors; the model has no terms for them, so the practical
    fix is a sync on each side of the meridian. A 23-minute tracking run drifted Dec
    -11.2 and RA +9.9 arcsec/min against -8.8 and +12.1 predicted by the fitted polar error;
    they agree within about 2.5 arcsec/min, so no separate tracking-rate error is needed. Four same-Dec gotos turning only the RA axis
    lay on one circle to 8 arcsec. The rows are pinned in `test_skywatcher_pointing.cpp`.
  - STILL UNVALIDATED on EQ-class hardware: the
    `":g"` high-speed ratio under fast slews, and the Dec-axis direction of
    `DeclinationRate` / `PulseGuide` North-South below the equator on the a2 < 0 branch (fixed in code from
    the pointing model -- see the KNOWN BUG below -- but not yet measured on the mount;
    a short autoguiding session is the cheapest check).
  - **PENDING BENCH TEST (not yet run): `a2 < 0` Dec-direction sign coverage.** Closes the
    gap above. Key realization (2026-09-07): `a2` is the raw Dec-axis angle relative to
    home (see `compute_ra_dec_locked()`) and is NOT coupled to the RA axis at all, so the
    `a2 < 0` branch does not require an actual GOTO across the meridian -- the same
    `MoveAxis` bench technique already used for `a2 > 0` reaches it directly, mirrored
    (`MoveAxis` is sky-referenced since #297: judge by `a2`, not by the sign of the rate):
    1. `Connected=true`, tracking on at sidereal, OTA mounted, daylight is fine (same
       setup as the `a2 > 0` session, 2026-09-06).
    2. `MoveAxis` the Dec axis to roughly **-0.5 deg from home** (the OPPOSITE direction
       from the `a2 > 0` session's +0.51 deg) so `a2 < 0`. Do NOT start from `a2 = 0`
       (Dec -90): reported Dec rises for either mechanical direction there, so the
       pass/fail signature is invisible right at home -- same caveat as the `a2 > 0` run.
    3. Sample reported `Declination` and raw `":j2"` counts via the `commandstring`
       passthrough around each command (same technique as the `a2 > 0` bring-up notes).
    4. `PulseGuide` North 5000 ms -> expect reported Dec to RISE; South -> back to
       baseline, net 0 counts.
    5. `DeclinationRate` +5"/s for ~60 s -> expect Dec rising roughly 300" (accounting for
       actual wall time as in the `a2 > 0` run); -5"/s -> back down; rate 0 -> no drift in
       30 s.
    6. Compare signs against the fix's table: on the `a2 < 0` (west) branch, southern
       sites should NEGATE (previously wrongly kept) and northern sites should KEEP
       (unchanged) -- the mirror image of the `a2 > 0` row already confirmed.
    This closes ONLY the sign-rule coverage gap. It does NOT validate `SideOfPier`
    reporting or automatic pier-flip behaviour during a real GOTO across the meridian --
    that was the separate plate-solved check above (2026-09-24), which needed an
    independent sky check to confirm a flip landed correctly.

#### KNOWN BUG (FIXED): DeclinationRate and PulseGuide North/South run backwards south of the equator

Found by static review on 2026-09-06 while auditing the hemisphere-conditional code
after the RA tracking-direction fix above -- NOT on hardware. Not model-specific: any
Sky-Watcher mount on this driver at a southern site was affected; northern sites never
were.

**Symptom.** Below the equator, a positive `DeclinationRate` drives the reported
Declination DOWN, and a `PulseGuide` North pushes the star further south. For an
autoguider this is the dangerous shape: every Dec correction lands on the wrong side, so
the guide loop diverges instead of converging. Magnitudes were always right, only the
direction was wrong -- exactly the signature of the RA bug above, which is why a
rate-only check never caught it.

**Mechanism.** Both `apply_dec_rate_offset_locked()` and the North/South branch of
`pulse_guide()` chose the axis direction with the plain rule "a2 >= 0 -> negate the
rate", derived from the northern pointing formula `dec = 90 - a2` (so d(dec)/d(a2) = -1
on that branch). But `compute_ra_dec_locked()` mirrors Dec below the equator
(`dec_sky = -(90 - a2) = a2 - 90` on the same branch), which flips the sign of that
derivative. Neither call site consulted `hemisphere_south_locked()`, so south of the
equator the rule was backwards on BOTH dec-axis branches. The full sign table:

| Site      | a2 >= 0 (east branch) | a2 < 0 (west branch) |
|-----------|-----------------------|----------------------|
| Northern  | negate (was correct)  | keep (was correct)   |
| Southern  | keep (was: negate)    | negate (was: keep)   |

**Why it survived.** The Wave 100i was ConformU-validated in the northern hemisphere,
where the rule is right, and the ConformU measured-rate tests that "confirmed" the sign
ran there. The southern-hemisphere hardware session (2026-09-06) exercised tracking and
`MoveAxis` -- and at that time `move_axis()` applied no sign transform at all, so it was never
exposed to this rule (since #297 it applies the same branch/hemisphere XOR).

**Fix (done).** Both call sites now negate when
`(branch_from_axis_locked(a2) > 0) != hemisphere_south_locked()` (XOR), which reproduces the
table above (the reader is the plain `a2 >= 0` sign outside the sub-arcsecond deadband at
the pole, see #459). Two loopback regressions on the EQM-35 Pro
profile at a southern site assert the ASCOM contract against the driver's own pointing
model -- reported Declination RISES under `+DeclinationRate` and after a North pulse --
and both were confirmed to fail before the fix (axis moved -19.97 arcsec and -11.25
arcsec respectively, the exact mirror of the passing northern-hemisphere cases). The
existing northern-hemisphere tests are untouched and still pass.

**Still open.** This is validated against the pointing model and the loopback
simulator, not measured on the mount. The cheapest hardware confirmation is a short
autoguiding session (PHD2 calibration reports the Dec direction directly) or a
plate-solved drift run with a non-zero `DeclinationRate`. Do this before ConformU: the
suite's offset-rate tests measure the Dec direction and will fail on the old code at a
southern site.

### Sky-Watcher SynLink Switch (dew heaters and sensors) — 2026-12-20

The SynLink (RK3566, AraOS image `araos-skywatcher-synlink-rk3566`) is a Switch in this vendor, not a mount driver:
`skywatcher_synlink_switch_driver.cpp`, built on `util::PowerPortSwitchDriver` (the shared rules are the GPIO section of
[ascom-contract](ascom-contract.instructions.md#gpio-power-switch--soft-pwm-drivers-general-rules)). Deltas only:

- **Pin map, metered on the unit:** port 11 (white, nearer the power input) = `pwmchip0` (PWM4, `fe6e0000.pwm`), port 12
  (black) = `pwmchip1` (PWM6, `fe6e0020.pwm`). `pwmchip2` (PWM7) reaches neither jack; leave it alone.
- **Kernel PWM, not soft-PWM** (decision 0027 rule 10). Stock period 2 s (`utility.sh PWM_PERIOD_NS`). After an
  export the channel reads `inversed` and disabled; the connect normalises it to `normal` keeping the jack's level.
  The kernel (6.18.43) refuses a period below the duty and a duty above the period, so the order is duty 0, period,
  polarity, enable, duty.
- **Permissions:** `AlpacaCore/external/SkyWatcher/synlink/99-skywatcher-synlink-pwm.rules` (packaged) exports `pwm0`
  and gives the `gpio` group the attributes; it checks the device-tree model for `SynLink` first.
- **Sensors** (1 s `util::PolledState` poll): SARADC `fe720000.saradc` (`iio:device0`) channel 1 is the 12 V input
  (`raw x scale / 1000 x 16.0376`), channel 2 the NTC jack (port 13: 10 k, beta 3950, `R = 10000 x adc / (1024 - adc)`,
  as the stock unigo agent). No probe reads ~895. A count of 880 or more answers
  DriverException, and so does a probe colder than about -10.7 degC, which reads the same; 30 or less is a short. The
  published range, -11 to 131 degC, is what the counts between them convert to (issue #3915); the probe's own limits
  are not known.
  `thermal_zone0` (`cpu-thermal`) is the SoC; zone 1 is the GPU, unused.
- The four DC outputs have no GPIO or regulator in the device tree: always on, not Switch channels.

### Sky-Watcher serial recovery tests (PR #522)

Each direct-driver instance owns its protocol wrapper; never use the legacy singleton
from a driver operation or worker. A second configured mount must not replace the first
mount's transport. Both HTTP disconnect endpoints deliver last-client cleanup even when
`get_connected()` is already false: link health is not proof that runtime state was reset.
A cable-pull followed by an HTTP connect tests the first relink branch because the router
probes link health first. The late-loss branch needs a deterministic probe seam and an
outstanding fake-board task; assert that the old task never sends commands to the new link.
Zero-byte reads are not themselves proof of removal; back off within the response deadline
so a hung-up-but-present tty cannot busy-spin, while retaining the quiet-board timeout policy.
- **The session open claims the tty with `TIOCEXCL` and re-applies the termios settings after every silent timeout** (#912): an outside open (a GPS probe at 9600) reprograms the shared line, and without the re-apply the latched link fault never cleared. `SerialLink::close()` issues `TIOCNXCL`, because the flag survives our close while any other fd holds the tty open. Since #1202 the probe opens claim too (a Probe claim plus `TIOCEXCL` for the probe's duration), and the re-apply is `SerialLink::restore_line_settings()`.
- **`findhomeissensorsearch` action**: true only when both axes report the home index feature (`has_home_indexer_`, the Wave), whose FindHome is AutoHome; other boards report `goto_stored_home`. Rule in [ascom-contract](ascom-contract.instructions.md#telescope-findhomeissensorsearch-action-every-telescope-driver).
