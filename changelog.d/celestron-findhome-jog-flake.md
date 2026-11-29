### Fixed (tests)

- **Celestron NexStar: the FindHome-over-a-jog case runs the home check itself** (tests, issue #2940): the case stepped the fake clock three times and expected the status poll to see the home land. A step taken before the poll has parked again is lost to it, so on a loaded runner all three steps could pass with no home check, and AtHome read false. The case now pauses the poll, runs one tick with `poll_status_now_for_testing()`, and resumes the poll for the rest of the case, as the other FindHome cases in the file do.
