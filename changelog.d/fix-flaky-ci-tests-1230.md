### Fixed (tests)

- **Tests that failed at random in CI are now stable** (AlpacaCore). The iOptron Alt/Az and end-of-motion tests read Slewing one time for each check. The Celestron CGX superseded-pulse test gives the last read enough real time, and the CGX re-home test starts the newer command only when the older one waits. The Rainbow Astro wrapper test uses a longer reply time for its frame checks, and the Sky-Watcher getter test allows for slow sanitizer builds.
- **The iOptron shared motion scenarios now run as two test cases** (AlpacaCore). As one case they came near the 900 s limit for one test in the nightly sanitizer build, and went over it one time.
