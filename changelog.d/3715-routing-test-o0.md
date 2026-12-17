### Fixed (CI)

- **The nightly build no longer runs out of time on one test file** (issue #3715). The compiler needed 42 to 69 minutes to optimize `test_routing.cpp`. The Release build now compiles this file without optimization, which takes about half a minute. The server code under test is still optimized.
