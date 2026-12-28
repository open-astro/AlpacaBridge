### Fixed
- **OnStep telescope: a tracking stop or restore that fails after a GOTO is reported to the client** (AlpacaCore, issue #3806): after a GOTO, the driver stops the tracking that the firmware turned on, or restores the tracking that the GOTO turned off. When the mount refused the stop, or the command failed, only a log line said so, and the client saw a successful slew. `Slewing` now raises the error until the next motion command or a reconnect, and a synchronous slew throws it. The log line is now INFO, not WARN.
- **iOptron telescope: problems found by a client's own GOTO are logged at INFO** (AlpacaCore, issue #3806): a low altitude limit that a GOTO or MoveAxis reads itself was logged at ERROR, and a maximum slewing speed or a status that could not be read before a GOTO at WARN. A client can repeat these commands, so the lines are now INFO. The levels at connect did not change.

### Added (tests)
- **iOptron and OnStep client-failure log cases** (issue #3806): two iOptron cases for the log levels at connect and before a GOTO, and one OnStep case for a refused tracking stop.
