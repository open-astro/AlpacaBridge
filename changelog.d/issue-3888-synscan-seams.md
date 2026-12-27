### Changed (tests)

- **SynScan test-seam fields**, issue #3888: the SynScan telescope (7 hooks, 4 thread factories) keeps its test seams as named fields of one struct, reached through `seams_for_testing()`, as #3887 did for OnStep and QHY. Each hook now has its own lock. No client-visible change; ConformU not re-run.
