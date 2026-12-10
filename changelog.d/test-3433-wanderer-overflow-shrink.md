### Changed (internal)

- **Tests: the Wanderer box overflow case now overflows on every run**, issue #3433. The fake serial port streamed the long run from the moment it was opened, so the probe could join it in the run's last 64 bytes or inside the frame and find the frame without ever overflowing its read (the coverage ratchet then saw the overflow branch as never run). The case now streams only after the probe's input flush, so the probe always reads the 100-byte run first. It replaces the 20000-byte free-running stream that #3434 added.
