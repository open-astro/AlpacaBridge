### Fixed

- **An iOptron mount stays on the target of an Alt/Az slew.** The mount starts to track when a GoTo ends, also when Tracking was off before it. After `SlewToAltAz` or `SlewToAltAzAsync` the mount then tracked away from the requested Alt/Az, `Tracking` changed to true without a command from the client, and the next Alt/Az slew was refused ("not allowed while Tracking is true"). The driver now turns tracking off again when the Alt/Az slew ends, before `Slewing` becomes false. If the client sets `Tracking` to true during the slew, the mount keeps tracking.
