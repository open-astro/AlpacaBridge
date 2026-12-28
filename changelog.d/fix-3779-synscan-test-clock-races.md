### Fixed (tests)

- **SynScan relink and owed-stop tests no longer fail at random under load**, issue #3779. Their fake clock could run through every step while a GOTO, Park or stop-check body the driver had just started was still on its first exchanges. These cases now turn on `FakeTaskClock::set_track_task_starts(true)`, so each step waits for such a body.
- **A fake clock that tracks body starts settles a body only once its slot reads it as ended**, issue #3779. `util::AsyncOperation` told its `TaskClock` that a body had returned just before it marked the body returned, so a test could step on while the driver still reported the motion running. The real clock ignores the call, so the driver does not change.
