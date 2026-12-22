### Changed (tests)

- **Celestron test-seam fields**, issue #3888: the Celestron NexStar telescope (10 hooks, 6 thread factories), the CGX telescope (8 hooks, 2 thread factories) and the focus motor (1 hook) keep their test seams as named fields of one struct per driver, as #3887 did for OnStep and QHY. The two telescopes use `nexstar_seams_for_testing()` and `cgx_seams_for_testing()`, the focus motor `seams_for_testing()`. Each hook now has its own lock. No client-visible change; ConformU not re-run.
