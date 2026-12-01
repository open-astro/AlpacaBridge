### Fixed (tests)

- **The ZWO wrapper reconnect case waits for the first fake server to count its connection** (issue #3099). "ZWO mount wrapper - connect refusals and a reconnect over a live link" in `test_zwo_mount_reply_sync.cpp` now waits, in real time, until the first server's accept thread has counted the first link. That link finishes its handshake in the listen backlog and carries no data, so under load the check could run before the accept thread did and fail with `0 == 1`. The wrapper did not change and the asserts did not change.
