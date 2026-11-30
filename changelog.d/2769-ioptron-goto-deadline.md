### Changed
- **iOptron mount: each GOTO gets its own deadline** (AlpacaCore, issue #2769): a GOTO that still moves past 2 x its longest axis turn / 6 degree/s (the driver's top axis rate) + 10 s is stopped with the verified stop, and Slewing (or the synchronous call) reports "did not end within N s"; before, only the flat 300 s bound stopped it. The longest axis turn covers both routes a German mount can take (the same pier side, or a meridian flip with the Dec axis over the site's pole), so a GOTO gets between 40 s and about 130 s. With no position or no site known, the 300 s cap still applies.

### Changed (tests)
- **iOptron GOTO deadline cases** (issue #2769): three new `[goto-safety]` cases (a short async GOTO stopped at 40 s, a synchronous one failed at 40 s, an async GOTO landed at 30 s not stopped), and six motion-bound cases moved from the flat 300 s to the GOTO's own deadline.
