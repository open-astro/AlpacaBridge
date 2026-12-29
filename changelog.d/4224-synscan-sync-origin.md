### Fixed

- **SynScan checks the starting position for an Alt-Az Park after Sync** (AlpacaCore). The driver no longer uses a position from before Sync to decide if a missed Park can repeat. See Breaking changes ([#4224](https://github.com/open-astro/AlpacaBridge/issues/4224)).

### Breaking changes

- **A SynScan Alt-Az Park immediately after Sync can fail without a retry.** **After upgrading:** If the first GOTO misses and the driver has no new horizontal position, check the mount and wait for a successful altitude and azimuth update before you request Park again ([#4224](https://github.com/open-astro/AlpacaBridge/issues/4224)).
