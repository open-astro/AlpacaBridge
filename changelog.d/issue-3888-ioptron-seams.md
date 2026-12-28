### Changed (tests)

- **iOptron test-seam fields**, issue #3888: the iOptron telescope (9 hooks, 7 thread factories), the iEFW filter wheel (1 hook) and the iGuider camera (2 thread factories) keep their test seams as named fields of one struct per driver, reached through `seams_for_testing()`, as #3887 did for OnStep and QHY. Each hook now has its own lock. No client-visible change; ConformU not re-run.
