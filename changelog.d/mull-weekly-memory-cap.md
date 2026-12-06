### Changed (tooling)

- **Weekly Mull run: each mutant capped at 3 GB of memory**, CI, refs #3259. The Run Mull step sets `ulimit -d` to 3 GB before `mull-runner-18`. A gphoto mutant that polls for the bulb file with a zero timeout grew past 20 GB before Mull's timeout fired, and the 16 GB arm64 runner lost contact with GitHub after two hours with no report. With the cap the mutant fails on `bad_alloc` within seconds and counts as killed; the unmutated gphoto binary passes under the same cap.
