### Fixed
- **remotealpaca Telescope: RightAscension and Declination follow a running rate offset** (AlpacaCore, issue #2923): the position came from the polled frame, up to a poll period old, so ConformU's extended RightAscensionRate and DeclinationRate tests measured the rate 12 to 16 % short at the 2 s poll. While this server's offsets run, the two getters (and DeviceState) now serve the frame's position plus the offsets times its age, re-anchored before each rate write and on each fresh frame; a stale frame, a slew, a pulse, Park, Tracking false or a non-sidereal TrackingRate serve the frame as read.

### Changed
- **Rate-offset model shared by OnStep and remotealpaca** (AlpacaCore, issue #2923): the anchor, extrapolation, re-anchor, drop and floor of the OnStep model (#2241) moved to `util/rate_offset_model.h`; OnStep behaviour is unchanged.

### Added (tests)
- **Rate-offset cases** (issue #2923): the remotealpaca rate measured within 1 % at three poll phases, the states and the stale frame that serve the frame as read, and the shared model's own cases.
