### Fixed

- **ZWO AM mount: a Tracking write during a MoveAxis is kept when the jog ends**, issue #4169. The driver put back the Tracking state from before the jog, so a client that turned Tracking off during a MoveAxis had it on again after `MoveAxis(axis, 0)` or a Disconnect, and one that turned it on had it off. The client's last write is now the state the mount has after the jog, also with both axes moving. Without a write, the jog's end puts back the state from before the jog, as before.
