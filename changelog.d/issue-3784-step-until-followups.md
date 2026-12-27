### Changed (tests)

- **Three more fake-clock steppers use the shared `step_until()`, and the check now finds their form**, issue #3784: the Sky-Watcher serial `tick_until()` and the SynScan blocking-slew `run_until()` stepped the clock through a one-step helper, so `scripts/check_docs_drift.py` check 33 did not see them. They now call `step_until()` (the Sky-Watcher `SettleRig::run_until()` moved in issue #3782), and check 33 follows a stepper through the other functions of its file. `step_pump_until()` in `test_skywatcher_motion_limits.cpp` is paced by real time and is exempt by name.
- **The stepped Bisque test calls start with `async_on_clock()`**, issue #3784: 35 blocking `park()`, `slew_to_coordinates()` and `slew_to_target()` calls in `test_bisque_telescope.cpp` that the case then steps were started with a plain `std::async`, which the clock cannot see until the call first waits on it. The 32 other `std::async` calls of the file first block off the clock or pin an interleaving, and are unchanged.
- **A spawn seam that drops its body uses `FakeTaskClock::spawn_without_body()`**, issue #3784: four seams (one Sky-Watcher, three iOptron) and the held CGX state poll of a clock passed as `TaskClock&` made a plain empty thread, which keeps `wait_for_quiescent()` false for the rest of the case. The testing instructions now state the rule.

### Fixed (tests)

- **Fake-clock helpers fail clearly instead of hanging or stepping on**, issue #3784: `FakeTaskClock::wait_for_quiescent()` no longer waits without limit for a waiter's mutex that another thread keeps; `wait_for_caller()` is `[[nodiscard]]`, its eight unchecked calls check it, and `async_on_clock()` fails the case when its call never reaches the clock.
