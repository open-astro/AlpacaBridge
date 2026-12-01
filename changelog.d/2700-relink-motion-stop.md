### Changed

- **Mount drivers keep the relink stop in the shared guard**, Bisque, Celestron NexStar, iOptron, Sky-Watcher, SynScan and ZWO AM drivers, issue #2700. The stop a lost link leaves owed to the next Connect is now held in `util::RelinkMotionStop` (`util/motion_guards.h`) instead of a flag of each driver's own. No behaviour change: a motion running when the link drops is still stopped first by the next Connect, a Connect whose stop fails still keeps it owed, and each driver clears it at the same point as before.
