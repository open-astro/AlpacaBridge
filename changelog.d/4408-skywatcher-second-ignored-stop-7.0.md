### Fixed
- **Sky-Watcher telescopes (direct connection): the next Connect stops a mount that ignored the stop of the `MoveAxis` time limit** (AlpacaCore), issue #4408.
  - Before: a `MoveAxis` reached its time limit (60 s by default), the mount took the driver's stop but moved on. When the mount then also ignored the next stop, for example that of a Disconnect, of `MoveAxis` with rate 0 or of a GOTO that failed, the next Connect sent nothing. The axis could go on moving with no time limit.
  - Now the next Connect sends the stop first, checks it, and sends it again if needed. When the axis still moves after that, `Slewing` reports an error.
  - After a stop of the time limit that the driver could not verify, a later stop that worked, or a new GOTO, now settles it. Before, a short link loss in the same session could still stop a mount that was tracking normally.
  - When the client disconnects before that stop is settled, the next Connect stops a mount that moves at that moment, also when it was at rest in between and another client started it. This includes tracking and a GOTO.
  - This was tested with simulated mounts only, not on a real mount.
