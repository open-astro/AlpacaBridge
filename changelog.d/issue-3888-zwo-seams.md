### Changed (tests)

- **ZWO test-seam fields**, issue #3888: the ZWO AM telescope (5 hooks, 5 thread factories), the EFW filter wheel (1 hook) and the ASI camera (2 hooks, 1 thread factory) keep their test seams as named fields of one struct per driver, reached through `seams_for_testing()`, as #3887 did for OnStep and QHY. The camera's were a factory argument before. Each hook now has its own lock. No client-visible change; ConformU not re-run.
