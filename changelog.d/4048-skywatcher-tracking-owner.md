### Fixed

- **Sky-Watcher (direct): `Tracking=false` is no longer lost** (AlpacaCore, issue #4048): it now also stops RA when it arrives while an AbortSlew or a `Tracking=true` still waits for an axis to stop.
- **Sky-Watcher (direct): `Tracking=false` no longer makes a Park or a FindHome fail** (AlpacaCore, issue #4048): the motion goes on, and Tracking is off at its end.
- **Sky-Watcher (direct): `Tracking=true` during a FindHome holds** (AlpacaCore, issue #4048): when Tracking reads false, the FindHome ends with an error on `Slewing` and RA tracks to the next command. When Tracking already reads true, the FindHome goes on, as before.
- **Sky-Watcher (direct): the end of a MoveAxis that interrupted a FindHome starts no axis** (AlpacaCore, issue #4048): Tracking is off then.
- **Sky-Watcher (direct): `Tracking=false` with a `DeclinationRate` set no longer stops a Dec MoveAxis or guide pulse** (AlpacaCore, issue #4048).
- **Sky-Watcher (direct): a MoveAxis no longer fails or stops because of a rate** (AlpacaCore, issue #4048): the driver does not start or stop a `DeclinationRate` or a slow rate on an axis that a MoveAxis has.
- **Sky-Watcher (direct): Tracking reads false when RA is at rest after a failed AbortSlew or Sync** (AlpacaCore, issue #4048): `Tracking=true` starts RA again. Before, it did nothing.
- **Sky-Watcher (direct): a `DeclinationRate` that the mount refused starts with the next write** (AlpacaCore, issue #4048): the same `DeclinationRate` or `Tracking=true` sends it again, or gives the error again.
- **Sky-Watcher (direct): a `DeclinationRate` that still moves Dec with Tracking off can be stopped** (AlpacaCore, issue #4048): `Tracking=false`, `DeclinationRate` 0 and a `TrackingRate` write stop it, also when a PulseGuide or a Sync could not stop Dec before. The motion limits watch it.
- **Sky-Watcher (direct): a Tracking change that takes RA from a MoveAxis ends that MoveAxis** (AlpacaCore, issue #4048): `Slewing` no longer stays true, and the MoveAxis time limit no longer turns Tracking off later.

### Added (tests)

- **Sky-Watcher Tracking ownership cases** (tests, issue #4048): 35 cases on the fake clock and the fake mount.
