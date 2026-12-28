### Fixed

- **SynScan: Park stops 0.5 degrees short of the celestial pole** (AlpacaCore, issue #4173): `Park` with no `SetPark` sent the handset a GoTo to the pole itself. On an EQM-35 Pro the handset drove the Dec axis away from the pole instead and ended about 105 degrees off, and the Park failed. Every equatorial park GoTo now stops at Dec +/-89.5, for the default position and for a `SetPark` position closer to the pole than that. An Alt-Az mount is not affected.
