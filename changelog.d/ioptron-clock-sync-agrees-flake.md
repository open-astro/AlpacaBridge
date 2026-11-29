### Fixed (tests)

- **iOptron: the "host clock change leaves a mount clock that already agrees alone" case no longer fails now and then** (iOptron tests, issue #2952): the test rig returned once the connect pass called its UTC hook, before the pass published. A re-sync that superseded the pass in that gap ran as the connect pass, so it never logged "already agrees". The rig now also waits until the clock-sync body returns, through a new `clock_sync_running_for_testing()` seam.
