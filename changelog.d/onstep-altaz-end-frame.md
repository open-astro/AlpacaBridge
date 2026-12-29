### Fixed

- **OnStep: Altitude and Azimuth are no longer one read stale when a slew ends**. The poll read `:GA#`/`:GZ#` only on every second tick, so when the tick that first showed a GOTO (or park, home search, MoveAxis) ended was not one of them, `Slewing` false was served beside the Alt/Az of a mid-slew tick until the next one, half a second to a second later. The tick that first shows a motion ended now reads them too.
