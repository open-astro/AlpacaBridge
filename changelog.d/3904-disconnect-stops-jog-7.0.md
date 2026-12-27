### Changed

- **iOptron, ZWO AM and OnStep telescopes: a Disconnect stops a running MoveAxis** (AlpacaCore, issue #3904, backport of #3945): a client that disconnected during a MoveAxis, a device removed in the web UI and a service shutdown left the axis turning, with no 60 s limit left to stop it (OnStep's firmware ends a move by itself after some seconds). The driver now sends the stop of each moving axis before it closes the link. An accepted GOTO still runs on. If the stop could not be sent, or the mount was not answering, the next Connect stops the mount first. Covered with simulated mounts only; not run on a rig.

### Fixed

- **ZWO AM telescope: a Disconnect right after a slew, Park or FindHome that replaces a MoveAxis stops the axis** (AlpacaCore, issue #3904): the driver forgot the MoveAxis as soon as the new command started, before the mount had its stop or the GOTO. It now remembers the MoveAxis until its stop went out. A slew also stops the MoveAxis before the GOTO, so a GOTO the mount refuses leaves no axis moving. When the stop cannot be sent, the new command fails, Slewing stays true and the time limit of the MoveAxis starts again. Covered with a simulated mount only; not run on a rig.
