### Changed

- **Mount drivers keep the relink stop in the shared guard**, Bisque, Celestron NexStar, iOptron, Sky-Watcher, SynScan and ZWO AM drivers, issue #2700. The stop a lost link leaves owed to the next Connect is now held in `util::RelinkMotionStop` (`util/motion_guards.h`) instead of a flag of each driver's own. A motion running when the link drops is still stopped first by the next Connect, and a Connect whose stop fails still keeps it owed.

### Fixed

- **A failed relink stop stays owed after a Connect that completes**, Celestron NexStar, issue #2700. A completed Connect used to clear the stop even when the mount did not answer it; now only a stop that went out clears it, so the next Connect sends it again.
- **Sky-Watcher tells an unconfirmed driver stop from a lost link**, issue #2700. A failure, cancelled-body, Unpark, AbortSlew or MoveAxis cap stop that did not reach or verify on the board is still stopped by the next Connect, which now logs it as an unconfirmed stop instead of a GoTo or MoveAxis that lost its link.
