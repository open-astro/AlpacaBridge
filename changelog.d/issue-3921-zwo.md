### Fixed
- **ZWO mounts: Tracking=false during a GOTO no longer ends the driver's watch over that GOTO** (AlpacaCore, issue #3921). The GOTO lost its time limit, its landing check and the stop a reconnect owes it. A new slew is still refused while Tracking is off.
- **ZWO mounts: tracking is no longer turned on under a Park** (AlpacaCore, issue #3921). A Tracking=true, or the end of a MoveAxis, could turn tracking on just before the park command, which an AM5 then ignores, or just after the mount had parked. Tracking=true is now refused in both cases.
- **ZWO mounts: a slew goes to the coordinates it was given** (AlpacaCore, issue #3921). A target that another client wrote at the same moment could redirect it.
- **ZWO mounts: a Connect while already connected keeps TrackingRate** (AlpacaCore, issue #3921).
- **ZWO mounts: a stop that could not be sent is sent again** (AlpacaCore, issue #3921). When the stop of an AbortSlew, or of the driver's own 15 minute limit, failed during a GOTO, the mount ran on with no limit, and a reconnect did not stop it either.
