### Fixed

- **iOptron: `PulseGuide` is refused until a `SlewToAltAz` has landed** (AlpacaCore, issue #4052): after the mount stops, the driver can send a second, correcting slew. Before that slew, the driver accepted a `PulseGuide`, and `Slewing` read false for a short time. The driver now refuses `PulseGuide`, `SetPark` and a new site position until the slew has ended, and `Slewing` stays true. A long pulse from before the slew no longer prevents the correction. Not tested on hardware.
