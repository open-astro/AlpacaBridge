### Fixed (tests)
- **The driver_rig `wait_until` thread case no longer fails at 49.7 ms**, AlpacaCore tests. The case started the setter thread's 50 ms sleep before it started its own clock, so a slow runner measured less than 50 ms (CI shard 2/3 on PR #2911: `49719 us >= 50 ms`). The clock now starts before the setter thread.
