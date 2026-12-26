### Fixed (tests)
- **iOptron: the test of a PulseGuide after an aborted MoveAxis waits for the verified stop** (issue #4017): it sent the pulse after a fixed number of polls. On a slow host the stop check still ran, and the driver correctly refused the pulse.
