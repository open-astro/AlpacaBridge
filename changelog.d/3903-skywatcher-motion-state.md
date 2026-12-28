### Fixed

- **Sky-Watcher: a GoTo that a MoveAxis interrupted no longer resumes when the MoveAxis ends** (SkyWatcher telescope, issue #3903), whether the client stops it or its time limit does. Tracking comes back when the client stops the MoveAxis on either axis; after the time limit it reads false. An AutoHome search that a MoveAxis interrupted sends no further phase and fails with an error on `Slewing`.
- **Sky-Watcher: `Tracking` and `TrackingRate` written during a GoTo hold after the landing** (SkyWatcher telescope, issue #3903). `Tracking` = false was undone at the landing. The GoTo now reaches its target and then leaves RA stopped, tracking, or at the new rate; the write sends nothing before that.
- **Sky-Watcher: a tracking restart that fails after a MoveAxis or a GoTo turns `Tracking` off and is raised by `Slewing`** (SkyWatcher telescope, issue #3903). `Tracking` read true with RA stopped, and only the log said so. A MoveAxis on RA that the mount refuses while tracking turns `Tracking` off as well.
- **Sky-Watcher: `AtHome` reads false once tracking, a rate offset or a pulse guide moves the mount** (SkyWatcher telescope, issue #3903). It stayed true, and `FindHome` then did nothing. `FindHome` now returns early only when both axes read at home, so with tracking on it goes home and turns tracking off.
- **Sky-Watcher over Wi-Fi: commands reach the mount again after the network route was lost and came back** (SkyWatcher telescope, issue #3903). The UDP socket stayed closed until a reconnect, `AbortSlew` included. Fake-only evidence for all five; the check on a bare mount is open.

### Added (tests)

- **Two shared mount scenarios: no further GoTo after a MoveAxis that interrupted one is stopped or reaches its time limit** (tests, issue #3903). OnStep skips both, since the mount takes no guide move during a GoTo. New Sky-Watcher cases are in `test_skywatcher_motion_state.cpp`.
