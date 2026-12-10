### Changed (internal)

- **Tests: two lines the coverage check counted only when stress timing reached them now run every time**, issue #3433. A Player One filter wheel Position read that loses a Disconnect between its connected check and its handle read says "Filter wheel handle not set" (a test-only hook, the one the move path already had, now also runs in the read). A Wanderer box connect over a run of bytes with no token end fills the probe's read buffer and still finds the frame behind it. No driver behaviour changes.
