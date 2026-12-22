### Fixed

- **iOptron HAE29C and HAE16 EQ: a GOTO lands on its target again, not up to about 14 arcsec east in RA** (AlpacaCore, issue #3449). Since 7.0 ends a GOTO on the mount's first stopped status, and these mounts report stopped about 0.3 s before the last small RA move of a GOTO ends. The driver's RA trim then measured a mount that was still moving: on a HAE29C (7.0.0~beta2) it saw 1.2 arcsec, sent no trim, and the mount came to rest 13 to 14 arcsec east, which ConformU's SyncToCoordinates check reported (6.0 passed). On these two models the driver now waits until two position reads half a second apart agree before it measures the trim or ends the GOTO, and again after each trim pulse; Slewing stays true meanwhile, and a PulseGuide sent then is refused, as during the rest of the GOTO, so the trim cannot undo it. An Alt/Az GOTO that ends untracked still lands on its first stopped status. A GOTO that never settles is still stopped at its deadline with an error that Slewing reports. Other iOptron models are unchanged.

### Added (tests)

- **iOptron settle gate: a HAE29C GOTO whose status reads stopped while RA still creeps trims the settled residual once and lands on the target, one whose position never settles is stopped at its deadline, an untracked Alt/Az GOTO lands at once with no trim, and a PulseGuide during the settle wait is refused** (issue #3449).
