### Changed (tests)

- **Bisque test-seam fields**, issue #3888: the Bisque telescope (5 hooks, 5 thread factories) keeps its test seams as named fields of one struct, reached through `seams_for_testing()`, as #3887 did for OnStep and QHY. Each hook now has its own lock. No client-visible change; ConformU not re-run.
