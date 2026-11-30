### Changed

- **NexStar AbortSlew stop check on the shared verified stop**, issue #2966 (part of #2698). After AbortSlew, a `MoveAxis(axis, 0)` that stops a GOTO, an Unpark that stops a Park, and the Park and FindHome deadline stops, the Celestron NexStar driver now runs its stop check through `util::run_verified_stop()` instead of its own copy of that loop. What the check reads, when it sends the stops again (each 1 s round, 3 stops in all) and the Slewing error of a stop that never verifies ("AbortSlew: the mount still reports motion after 3 stops") do not change.
