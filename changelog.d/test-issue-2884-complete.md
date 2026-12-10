### Fixed

- Preserve the original iFR serial error when a cable pull also prevents restoring Reverse after a failed Sync.
- Report an iOptron stop verification worker's failure to start through Slewing. Preserve a client's fractional site elevation across a background clock synchronization.
- Send a stop first when reconnecting an iOptron mount after a lost GOTO reply leaves its motion uncertain (#3084).
- Reject out-of-range mount coordinates during connection and when reporting a GPS fix (#3087).
- Release the iOptron mount connection before notifying the logging sink about link loss (#3088).

### Changed

- Exercise serial recovery, shared focuser/rotator sessions, image cropping, cached site reads and bounded mount motion with the iOptron fakes.
