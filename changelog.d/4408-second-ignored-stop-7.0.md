### Fixed
- **SynScan, iOptron, OnStep and Bisque Paramount telescopes: the next Connect stops a mount that ignored the stop of the `MoveAxis` time limit** (AlpacaCore), issue #4408.
  - Before: a `MoveAxis` reached its time limit (60 s by default), the mount took the driver's stop but moved on, and `Slewing` reported that the stop failed. When the mount then also ignored the stop of a Disconnect or of a second `MoveAxis` stop, the next Connect sent nothing. The mount could go on moving with no time limit.
  - Now the next Connect sends the stop first. SynScan, iOptron and OnStep check it and send it again if needed, up to three times in all. When the mount still moves after that, the Connect fails on SynScan, and `Slewing` reports an error on iOptron and OnStep. On Bisque the stop is sent once and is not checked, because TheSkyX does not report this kind of motion.
  - On iOptron the same is true for the stop at the mount's altitude limit.
  - A mount that is at rest can get this one extra stop, when the driver could not verify the stop of the time limit, or when the client disconnects while the driver still checks it. On SynScan, iOptron and OnStep the extra stop also ends a GOTO that runs at that moment, for example one that another client started in between.
  - This was tested with simulated mounts only, not on a real mount.
