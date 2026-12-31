# Tracking during MoveAxis

[Issue #4215](https://github.com/open-astro/AlpacaBridge/issues/4215) checks the
[Tracking rule](../.github/instructions/ascom-contract.instructions.md#a-tracking-write-during-a-moveaxis-wins-all-mount-drivers).
The last successful Tracking write during a jog wins when the jog ends.
A driver can preserve that value without sending another command.

## Results

Each entry covers both on and off. The shared scenarios use simulated mounts.
The start, restore and refusal cases also rely on inspection of the driver and protocol wrapper.
No hardware run established how a real mount handles a Tracking command during motion.
AbortSlew, GOTO, Park and FindHome have their own rules.

| Case | iOptron | OnStep | NexStar | SynScan | Bisque |
| --- | --- | --- | --- | --- | --- |
| Zero rate | Pass | Pass | Pass | Pass | Pass |
| Both axes, then stop each | Pass | Pass | Pass | Pass | Pass |
| Disconnect | Pass | Pass | Pass | Pass | Pass |
| Write during start | Serialized | Serialized | Serialized | Serialized | Serialized |
| Write between stop and restore | Serialized | No restore | No restore | Serialized | No restore |
| Write the same value | Pass | Pass | Pass | Pass | Pass |
| Refused write | No refusal reply defined | Pass | Pass | Pass for detected failure | Pass |
| Time limit | Pass | Pass | Pass | Fixed verification race | Pass |

The native Celestron CGX driver (#4316) keeps the last Tracking write and leaves the
moving motor alone. The shared TrackingDuringJog scenario checks both values on the
fake mount, with one axis, both axes and the time limit. A disconnect stops tracking.
Wait for a guide pulse to finish before starting a jog. The CGX refuses PulseGuide
during a jog on either axis because a stop or tracking restore can write both motors.

If the time limit stops a jog, Slewing reports the timeout. When both axes have
stopped, send MoveAxis with rate zero on the timed-out axis to clear the report.
If the other axis is still jogging, a zero rate on the idle axis leaves that jog
and the timeout report in place. To stop both axes and verify the stop, call
AbortSlew. Wait for Slewing to return false and confirm Tracking is on before
resuming guiding.

On a bare northern CGX over USB, tracking resumed after each RA move at ±3 degrees
per second and ten alternating RA moves at ±4 degrees per second.
Tracking stayed off after both Dec moves at ±1 degree per second.
ConformU verified both tracking states after moves on each axis over USB and SkyPortal Direct Connect.
These hardware checks left the requested tracking mode unchanged during each move.

## How each driver preserves the write

- **iOptron** holds the operation lock through the start or manual stop. A successful
  `set_tracking` replaces `tracking_after_motion_` even for the same value.
  `restore_tracking_when_axes_idle_locked` waits for the last axis, including a timed stop.
  Disconnect uses the two axis stops that preserve Tracking. The RS-232 v3.10 protocol
  defines only a success reply for the write. A send error precedes the saved update.
  The wrapper drains the reply and cannot detect silent rejection.
- **OnStep** orders the start and Tracking write under the same operation lock.
  A refusal leaves the cached value alone unless the mount confirms the requested state.
  The driver saves Tracking for a GOTO only. The manual stop, time limit and disconnect
  send direction stops without writing Tracking.
- **Celestron NexStar** uses the same send gate for a jog and a Tracking write.
  The setter sends the mode even for a matching value and updates it after success.
  `send_over_jogs_locked` schedules a restore for other motions. An ordinary jog
  schedules none. The time limit and disconnect send axis stops.
- **SynScan** keeps the requested mode while either axis jogs. The handset can report
  a temporary mode during motion, so `refresh_tracking_mode_locked` keeps the cache.
  A manual RA stop reads that mode in its turn on the wire. It sends rate zero and
  restores a positive mode before the next writer can send. Disconnect also restores
  the held RA mode. Dec needs no restore. A failed write during an ordinary jog
  leaves the mode unchanged. After a previous unconfirmed RA restore, a timed-out
  Tracking write records the requested mode so a request to stop tracking cannot
  cause a later restart. A timeout cannot establish a mount refusal.
- **Bisque** serializes TheSkyX commands in `send_ok_command_internal`.
  `set_tracking` sends the requested value and updates the cache after success.
  TheSkyX starts open-loop motion with DoCommand(9). DoCommand(10) stops both
  axes, including on disconnect or timeout. No stop sends SetTracking. Whether
  TheSkyX itself changes Tracking at a stop remains unverified.

## SynScan stop verification

The time limit could restore Tracking, accept a newer client write, then publish
the earlier mode a second time when the position check finished. A later RA stop
could even restart tracking. A failed restore could also hide a successful write
that turned tracking on. The driver now records the restore result when the
exchange ends. Verification clears the jog without publishing a mode.

The [shared scenarios](../AlpacaCore/tests/mount_scenarios.h) check the mount state
and exercise a write during stop verification. The [SynScan regression](../AlpacaCore/tests/test_synscan_async_slew_failure.cpp)
also checks the next stop after a successful or failed restore.
