### Changed (tests)

- **The mutation baselines of the mount drivers match the code again** (#4190). 130 entries whose source line changed or went away are removed, nine of them because of #4147. One Sky-Watcher case now also checks an RA axis that moves on after a stop, and new OnStep and ZWO AM cases check a stop check that cannot start after a Disconnect or a lost link. A new ZWO AM case checks that a synchronous slew ends with the reason when its stop is not verified. The survivors that are left on the changed lines are accepted with a written reason.
