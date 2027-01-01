### Fixed (tests)

- **Three telescope tests no longer fail at random on a slow CI machine** (AlpacaCore). The Rainbow Astro tests wait for the status poll before each clock step. The Celestron CGX test of a repeated stop runs on the clock of the test. The OnStep test of the getters holds the reply of the mount and does not measure time.
