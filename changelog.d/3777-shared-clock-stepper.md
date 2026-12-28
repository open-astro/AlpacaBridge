### Changed (tests)

- **One shared way to step the fake clock**, issue #3777: `step_until()` in `AlpacaCore/tests/driver_rig.h` steps virtual time until a predicate holds. It moves the clock only when every thread the clock knows is parked on it again (`FakeTaskClock::wait_for_quiescent()`), so a case no longer names how many driver threads should be waiting. The 27 per-file helpers in the Bisque, Celestron, Sky-Watcher, SynScan and ZWO mount tests now call it, and `scripts/check_docs_drift.py` check 33 refuses a new copy.
