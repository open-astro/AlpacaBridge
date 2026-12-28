### Fixed (tests)

- A destroyed fake serial port keeps its `/dev/pts` number (`PtyPair`), so a driver that tries its old path again cannot take the port of a test in another process. This was the random failure of the QHYCFW3 auto-detect scan case.
- The Bisque case for an AbortSlew that lands on the FindHome reply holds the FindHome body at a new test hook. The old hold kept a lock that AbortSlew needs, so the case waited 20 s on each run and then failed at random.
- The checks that a getter answers within 20 ms repeat a try that a busy host made slow, and still fail for a getter that waits. The nightly run hid such failures in the Sky-Watcher and iOptron cases behind its rerun.
- The QHY Q-Focuser cases for the quiet window after a telemetry reply no longer fail when a telemetry reply after the connect comes late, and they repeat a slow time measurement.
