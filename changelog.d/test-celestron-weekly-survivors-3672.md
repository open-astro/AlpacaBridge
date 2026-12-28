### Fixed (tests)

- **The Celestron DestinationSideOfPier result is checked at any time of day** (AlpacaCore, issue #3672). The earlier cases aimed at the wall clock's sidereal time, so a driver that ignored the sidereal time passed them for half of every day. A new case reads one RA at two UTCDate values 12 hours apart and requires both pier sides.
