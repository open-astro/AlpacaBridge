### Changed (tests)

- **Test-seam fields**, issue #3887: a driver's test hooks and thread-factory seams are named fields of one struct (`util::TestHook`, `util::TestSpawn` in `util/test_seams.h`), reached through one `seams_for_testing()` per driver that throws on another vendor's driver. The OnStep telescope (13 hooks, 7 thread factories) and the QHY camera (2 and 2) move to it, in place of one free function, one setter and one runner per seam. No client-visible change; ConformU not re-run.
