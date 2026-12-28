### Changed (tests)

- **The mutation baselines of the mount drivers match the code again** (#4190). 130 entries whose source line changed or went away are removed, nine of them because of #4147. One Sky-Watcher case now also checks an RA axis that moves on after a stop, and a new OnStep case checks a stop check that cannot start after a Disconnect. The survivors that are left on the changed lines are accepted with a written reason.
