### Breaking changes
- **Remote Alpaca telescope: IsPulseGuiding raises PropertyNotImplemented when the mount cannot pulse guide** (AlpacaCore, issue #4022): it passed on the answer of the other server, which could be false. This affects a mount whose CanPulseGuide is false. **After upgrading:** a client that reads IsPulseGuiding from such a mount must read CanPulseGuide first.

### Fixed
- **Remote Alpaca telescope: the position follows a rate offset on a mount that cannot pulse guide** (AlpacaCore, issue #4022): with a RightAscensionRate or DeclinationRate set, RightAscension and Declination changed only once for each poll when the other server had no IsPulseGuiding.
- **Remote Alpaca telescope and camera: PulseGuide is refused when CanPulseGuide is false** (AlpacaCore, issue #4022): the driver sent the command to the other server. It now raises MethodNotImplemented and sends nothing.
- **Remote Alpaca telescope: an axis that the other server does not stop after a reconnect has the 60 s limit** (AlpacaCore, issue #4022): when the link was lost during a MoveAxis and the other server then refused both stops, the axis could move on with no time limit. The driver now sends the stop again after 60 s, and `Slewing` reports the result.
- **Remote Alpaca telescope: a MoveAxis that was stopped after a reconnect is forgotten** (AlpacaCore, issue #4022): after a second lost link the driver could take the stopped axis for one that still moved.

### Added (tests)
- **Remote Alpaca pulse guiding, relink and switch cases** (issue #4022): seven new cases, one of them for a switch whose CanAsync and StateChangeComplete both answer an error.
