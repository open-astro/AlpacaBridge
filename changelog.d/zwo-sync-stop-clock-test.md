### Fixed (tests)

- **Two ZWO telescope clock tests no longer fail on a busy machine** (AlpacaCore). "A Sync that cannot read the stop of a MoveAxis keeps Slewing" and "a repeated time and site refusal reaches the synchronous slew caller" moved the simulated clock before the call under test had started its first wait on that clock. On a loaded runner all 5 s of simulated time passed first, the clock then stood still, and the call never returned. The tests now start the call and wait until it is on the clock before they move the time. No production code changes.
