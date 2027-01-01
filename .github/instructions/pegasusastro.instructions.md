---
applyTo: "AlpacaCore/src/vendors/pegasusastro/**,AlpacaCore/include/alpacacore/vendor/pegasusastro/**,AlpacaCore/tests/*pegasusastro*,AlpacaCore/conformu/PegasusAstro/**"
---

### Pegasus Astro

Devices: Rotator (Falcon Rotator v2, M68). The first Falcon Rotator speaks another protocol and is refused at the
handshake.

Protocol: [`FalconRotator2-protocol.md`](../../AlpacaCore/external/PegasusAstro/FalconRotator2-protocol.md), from the
vendor's command list and INDI's `drivers/rotator/pegasus_falconv2.cpp`. ConformU 4.6.0 on a real unit (firmware 2.1 and 2.3):
0 errors, 0 issues, 0 timing issues, report in `AlpacaCore/conformu/PegasusAstro/Falcon Rotator v2/`.

- State is served from a `util::PolledState` (one `FA` every 250 ms); a getter never touches the port. A frame is
  stale once it is older than 500 ms; stale alone never refuses. Three failed polls in a row latch a fault and the
  angles, `IsMoving` and `Reverse` then throw `DriverException`; the next good poll clears it. A fault that stands
  for `util::kLinkStalenessBound`, or a pulled cable at once, loses the link
  ([decision 0009](../../docs/decisions/0009-link-loss-and-relink-policy.md)).
- Lock order: `transition_mutex_`, `command_mutex_` (I/O-level: an exchange and its state commit), the wrapper's wire
  lock, `mutex_` (short leaf). Getters take `mutex_` only.
- **Direction**: the unit's own angle grows clockwise seen from the camera side (measured on firmware 2.1 and 2.3), ASCOM's
  grows counterclockwise, so `MechanicalPosition` is 360 minus the unit's angle and differs from the angle Pegasus
  Astro's software shows. `Reverse` serves the unit's own angle.
- Sync and Reverse are the driver's, stored by `util::RotatorSyncOffsetStore`
  ([decision 0008](../../docs/decisions/0008-rotator-sync-offset-persistence.md)). Never send `SD` or `FN`: `SD` would
  shift `MechanicalPosition`, and how either acts on the unit's cable limit is not documented. Reverse is relative to
  the unit's own direction flag in the `FA` report.
- The unit's 220 degree cable limit (`FLIM`) is read at connect and never written; the driver logs a warning when it
  is off. With it on, a move can go the long way round, so a move has no time limit: it runs while `FA` says so.
- `IsMoving`: true from the `MD` until a poll asked after it finds the motor stopped within 0.05 degrees of the
  target. A stop elsewhere that lasts 2 s, or a motor that has not started 5 s after the command, is a failed move:
  `IsMoving` throws `DriverException` until the next Move, Halt or reconnect.
- A Move whose answer is lost or odd throws and reads as moving, because the motor may be turning. A Halt or a
  Disconnect cancels a Move that is still waiting to be sent (`motion_generation_`). Halt is sent even while a fault
  stands, twice when the first is not answered `FH:1` or cannot be written on a link that is still up.
- A Move is recorded only in the session that sent it (`session_`): one that a Disconnect overtakes after the send is
  not judged after the next Connect.
- Auto-detect probes only ports whose USB descriptor names `FalconRotator2`: the vendor id is Espressif's and the
  manufacturer string is on the maker's other devices too.
- Field derotation, the speed setting and Wi-Fi are not exposed.
