### Fixed
- **iOptron mount: a GOTO is no longer stopped early after the slewing speed is lowered on the hand controller** (AlpacaCore, issue #2769): the GOTO deadline used the maximum slewing speed (`:GSR#`) read at connect, so a speed lowered while connected gave the next GOTO too short a deadline and a healthy slew could be stopped before it arrived (a 90 degree turn at 256x takes about 84 s; its deadline was 40 s). Every GOTO now reads the speed again before it is sent and lengthens its deadline to match; a read that fails gives that GOTO the 300 s cap. New in the 7.0 betas; 6.0 has only the 300 s cap.

### Changed (tests)
- **iOptron GOTO deadline cases** (issue #2769): four `[goto-safety]` cases change the fake mount's `:GSR#` speed while connected (async equatorial and Alt/Az GOTOs that are not stopped at 90 s, one that never arrives stopped at 179 s, a synchronous one that waits 179 s, and a raised speed that shortens only the next GOTO's deadline).
