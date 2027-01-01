### Fixed
- **Remote Alpaca telescope: the next Connect stops a mount that ignored the stop of the `MoveAxis` time limit** (AlpacaCore), issue #4421.
  - Before: a `MoveAxis` reached its time limit of 60 s, and the upstream server answered the driver's stop, but the mount moved on. When the mount then also ignored the next stop, for example that of a Disconnect, of `MoveAxis` with rate 0 or of `AbortSlew`, the next Connect sent nothing. The axis could go on moving with no time limit.
  - Now the next Connect sends `AbortSlew` and a `MoveAxis` stop for each movable axis first. The driver does not check whether the mount then stops.
  - A mount that is at rest can get this extra stop once. This happens when the client disconnects while the driver still checks the stop of the time limit, after the driver could not verify it, or before the polls have seen the mount at rest after a later stop.
  - The extra stop also ends a motion that another client of the upstream server started in between, such as a GOTO or a `MoveAxis`.
  - In all other cases, a mount that obeys the stop of the time limit gets the same commands as before.
  - This was tested with a simulated upstream server only, not on a real mount.
