### Changed (tests)

- **Sky-Watcher test-seam fields**, issue #3888: the Sky-Watcher telescope keeps its test seams (10 hooks, 11 thread factories, the pulse guide's one per axis) as named fields of one struct, reached through `seams_for_testing()`, as #3887 did for OnStep and QHY. Each hook now has its own lock. No client-visible change; ConformU not re-run.
