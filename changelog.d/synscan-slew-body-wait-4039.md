### Fixed (tests)

- **Five SynScan tests no longer fail at random on a slow computer** (issue #4039), tests only. They went on as soon as `Slewing` changed, while the thread of the slew or of the stop check was still at work. They now wait until that thread has returned.
