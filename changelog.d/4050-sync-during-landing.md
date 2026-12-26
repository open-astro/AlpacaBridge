### Fixed

- **OnStep, Celestron NexStar and Bisque mounts: a Sync just after a GOTO arrives no longer reports a failed slew** (AlpacaCore, #4050). The driver compares the position with the target of the GOTO shortly after the mount arrives. A Sync before that check moved the coordinates, and a change of more than 10 arcmin made `Slewing` raise a failed slew. The driver now refuses `SyncToCoordinates` and `SyncToTarget`, and on OnStep also `SyncToAltAz`, with `InvalidOperation` until the slew is complete. Wait until `Slewing` is false before you sync. Not tested on hardware.
