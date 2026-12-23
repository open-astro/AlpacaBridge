### Fixed
- **iOptron: a Connect or Disconnect that meets a lost link ends the old session first** (AlpacaCore, issue #3921). A link lost while the call waited for its locks left the old session's work running and forgot the stop it owed the mount.
- **iOptron: an AbortSlew whose stop cannot be sent keeps the motion's time limit and the stored slew error** (AlpacaCore, issue #3921). A GOTO, Park or FindHome then ran on with no limit.
- **iOptron: a Connect succeeds when the clock sync cannot start** (AlpacaCore, issue #3921). It failed with the driver already connected.
- **iOptron: a guide pulse no longer reports the position from before a slew** (AlpacaCore, issue #3921).
- **iOptron: the driver's own blocking slew no longer reports success when something else ended it** (AlpacaCore, issue #3921). After an AbortSlew, or a Disconnect and Connect, the call returned as if the mount had arrived. Alpaca requests do not use this call.
- **iOptron: an Unpark during a slew no longer ends the slew's time limit or its settle time** (AlpacaCore, issue #3921).
