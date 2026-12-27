### Fixed

- **Rainbow Astro telescopes: the guide direction is right after a MoveAxis through the pole** (AlpacaCore, issue #3986): a mount that does not report its Dec-axis angle (possibly the MC models) kept the old pier side after a MoveAxis on axis 1 through the pole. SideOfPier was then wrong, and the North and South directions of PulseGuide and MoveAxis were reversed until the next GOTO, Park or Find Home. The driver now follows the reported position during such a move and for 5 seconds after its stop, and it changes the side when the right ascension jumps by 12 hours at the pole. It reads the position again before the next North or South command, and refuses that command if the mount does not answer. Not tested on hardware.
- **Rainbow Astro telescopes: SideOfPier stays correct during a Sync** (AlpacaCore, issue #3986): for a short time after a Sync, the driver could use the new Dec-axis offset with the old Dec-axis angle and report the wrong pier side. It now stores the two values together.

### Added (tests)

- **Rainbow Astro Dec moves through the pole** (issue #3986): the test mount now lets a Dec move go through the pole. Cases cover each end of such a move, both hemispheres, a mount that tracked past the meridian, and a Sync. The AbortSlew case that slept for 200 ms now waits until AbortSlew is seen waiting for the I/O lock.
