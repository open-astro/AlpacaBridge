### Fixed (tests)

- **Celestron parked-Tracking case: the step budget no longer runs out before the park body reaches the clock** (tests, issue #3098): "Celestron Telescope Driver - enabling Tracking while parked is refused with InvalidWhileParked" stepped the task clock 600 times while waiting only for threads each step woke, so on a loaded runner a park body that started late found all 600 steps spent on the status poll and AtPark read false. Each step now first waits for both the status poll and the park body to be on the clock, as `advance_until` in the async-park tests does (#1949).
