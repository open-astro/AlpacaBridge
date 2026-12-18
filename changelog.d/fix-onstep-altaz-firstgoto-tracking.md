### Fixed

- **The first Alt/Az slew after an OnStepX boot or home reset no longer leaves tracking on.** OnStepX turns tracking on for its first GOTO, so a slew sent with Tracking off ended tracking and the mount drifted off the requested Alt/Az; the driver now sends `:ST0#` when a slew that started untracked ends tracked, and a client's own `Tracking` write during the slew is left alone.
