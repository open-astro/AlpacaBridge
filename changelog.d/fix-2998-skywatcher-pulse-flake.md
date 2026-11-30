### Fixed (tests)

- **Sky-Watcher pulse-end restart SiteLatitude case no longer times out on a loaded runner** (issue #2998). In "SiteLatitude crossing inside the pulse-end restart stop-wait reverses RA", the case held the RA status at "running" as soon as the fake counted the dispatch `:K`. On a loaded runner that came before the dispatch stop-wait read the axis stopped, so the dispatch timed out and the pulse-end stop never came. The case now waits for the dispatch `:J`, which goes out only after that read. The waits did not change.
