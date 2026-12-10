### Fixed

- **Celestron NexStar: Park with no SetPark aims at the mount's sidereal time, not the host's** (issue #3426). The default park target (#3383) took local sidereal time from the host clock, while `SiderealTime` and the pier-side gate follow UTCDate once it is known. With a mount clock 3 h off the host's, the park GOTO landed 3 sidereal hours of RA away from Az 0, Alt 0 or the pole. Test: `Celestron Park without SetPark - the default target follows UTCDate, not the host clock`.
