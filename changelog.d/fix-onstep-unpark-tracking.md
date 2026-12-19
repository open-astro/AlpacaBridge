### Fixed

- **OnStep: Tracking reads true at once after an Unpark on OnStepX, and a Tracking write that changes nothing keeps a GOTO's far-miss check.** OnStepX turns tracking on when it unparks, but `Tracking` kept the old value until the next poll. A client's `Tracking` write during a GOTO dropped the check that stops a GOTO that ended far from its target even when the write changed nothing; now only a write that changes the tracking drops it.
