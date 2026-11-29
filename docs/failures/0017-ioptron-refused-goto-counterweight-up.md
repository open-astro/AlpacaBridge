# iOptron refused GoTo re-sent as a counterweight-up slew

## Summary

A user's iOptron HAE29C, driven over Wi-Fi by Ara's polar alignment with
AlpacaBridge 4.2.0, was rotated in RA into the tripod. Polar alignment turns
the mount with ordinary GoTos. When the firmware refused a GoTo (`:MS1#`
answered `0`: "target below altitude limit or exceeds mechanical limits"), the
iOptron driver sent it again as `:MS2#`, which the iOptron command language
defines as "slew to counterweight up position". From 3.0.0 to 4.2.0, if that
was refused too, the driver lowered the mount's altitude limit to -89 degrees,
set the meridian treatment to flip 30 degrees past the meridian, and tried both
again. The mount firmware was the one layer that knew the target was unsafe,
and the driver overrode it. Clients could not see the result, because the
driver computes SideOfPier and DestinationSideOfPier from the hour-angle sign,
so a counterweight-up arrival reports the same pier side as a normal one.

Since 6.0, a refused GoTo is an error that is never re-sent or re-aimed (#2510).
Raw `Command*` calls cannot send motion, limit, site or time commands unless the
device's `allowRawMotionCommands` setting is on (#2846). AbortSlew sends its
stop even when the status read before it fails (#2510). A read-only
`motionsafety` Action (PR #<this PR>, issue #2819) lets polar-alignment clients
refuse an AlpacaBridge build without these fixes. Parent issue: #2395.

## Root Cause

1. `dispatch_slew_command_locked()` followed a refused `:MS1#` with
   `slew_to_ra_dec_cw_up()`. The fallback was added in f4d620d6 and the
   `:SAL`/`:SMT` limit writes in bed4a391; both shipped in every tagged release
   from 3.0.0. #763 (1c423599, 5.0.0-beta.1) removed the limit writes but kept
   the `:MS2#` re-aim through 5.0.x and the 6.0 betas.
2. SideOfPier and DestinationSideOfPier come from the hour angle, not the
   mount, so no client check of pier side could detect a counterweight-up
   arrival.
3. `CommandBlind`, `CommandBool` and `CommandString` passed any string to the
   mount on iOptron, Celestron NexStar, OnStep, Sky-Watcher direct (bypassing
   the #436 motion limits), SynScan and ZWO AM. A client could send `:MS2#` or
   `:SAL-89#` whatever the GoTo path did.
4. AbortSlew read the mount status for its parked check before sending `:Q#`.
   A failed read on a flaky link threw and the stop was never sent.
5. The tests could not see it. The fake's refusal mode refused `:MS1#` and
   `:MS2#` alike, so the fallback never moved the fake, and the #763 test did
   not count `:MS2#`.

The driver log from that night held only warnings and errors and does not
record which commands were sent. The fixes close every driver path that could
have produced the motion. The client-side contributions (Ara's turn planning
and Stop, the guider's Static PA motion) are recorded in
open-astro/openastro-ara#2048 and open-astro/openastro-guider#112.

## Prevention

- Rule "Motion fails closed (all telescope drivers)" in
  [`ascom-contract.instructions.md`](../../.github/instructions/ascom-contract.instructions.md):
  a refusal is an error, never re-sent or re-aimed; the driver never writes the
  mount's limits; a missing or unknown reply is not acceptance; AbortSlew sends
  its stop before any check that can fail; raw pass-through never carries
  motion, limit, site or time commands by default; a client treats a raised
  Slewing as a failed move.
- #2510: `slew_to_ra_dec_cw_up()` is deleted. A refused GoTo throws
  `DriverException` "Slew rejected by mount - target may violate altitude
  limits" from a synchronous initiator, and an async one makes Slewing raise
  "<label> failed: mount rejected the target". AbortSlew sends `:Q#` first;
  InvalidWhileParked needs a successful read.
- #2846: `util/raw_command_policy.h` limits `Command*` to each protocol's
  reads. The per-device `allowRawMotionCommands` setting (web UI only, default
  off; `TelescopeDriver::allow_raw_motion_commands()`) lifts it, and
  `motionsafety` then reports `raw_motion_filter:false`.
- #2819: `Action("motionsafety")` (version 1, `util/motion_safety.h`). Ara and
  openastro-guider refuse automated polar alignment on an AlpacaBridge build
  without it. iOptron reports
  `{"version":1,"refusal_reaim":false,"raw_motion_filter":true,"pier_side_source":"ha_model","driver_limits":true}`.
- Regression tests (fake only), tag `[goto-safety]`:
  - `iOptron goto-safety - a GOTO refused on :MS1# is never re-aimed counterweight-up (:MS2#)`
    and `iOptron - a refused GOTO never writes the altitude limit or meridian treatment (#763)`
    (`test_ioptron_async_slew_failure.cpp`). The fake mode
    `FakeIoptronMount::set_reject_normal_goto()` lets `:MS2#` move the fake, so
    a regression shows as motion.
  - `iOptron AbortSlew - the stop goes out when the status read for the parked check fails`
    (`test_ioptron_abort_slew.cpp`).
  - `iOptron Command* refuses motion and limit commands and sends nothing` and
    `iOptron Command* refuses a read with a motion command behind it`
    (`test_ioptron_telescope.cpp`), and the `[raw-command-policy]` cases.
  - `iOptron motionsafety reports its v1 payload and sends nothing` and
    `iOptron motionsafety reports no raw motion filter while raw motion commands are allowed`
    (`test_ioptron_telescope.cpp`), and the other drivers' `motionsafety` cases.

Coverage that is manual or still missing:

- The #2768 rig checks were not run: ConformU on a bare HAE29C over USB and
  over Wi-Fi, and the firmware's real `:MS1#` replies over Wi-Fi.
- SideOfPier is still the hour-angle model (`pier_side_source:"ha_model"`)
  until the `:GEP#` pier digit is read.
- A limit that a 3.x or 4.x driver left at -89 degrees stays in the mount's
  memory until the user resets it in the hand controller; the driver does not
  read it.

## Evidence

- Code: `ioptron_telescope_driver.cpp` `dispatch_slew_command_locked()` (the
  refusal handling, "mount rejected the target") and the `command_*` members;
  v4.2.0 lines 1867-1995; protocol document
  `RS-232_Command_Language2014V310.md` 571-588.
- Issues and PRs: #2395, #2396, #2510, #2818 and #2846, #2819 and PR #<this
  PR>, #2768, open-astro/openastro-ara#2048, open-astro/openastro-guider#112,
  #763, #436, #728.
- Tests: the cases listed under Prevention, on fakes only. Rig: none; the #2768
  checks were not run.
