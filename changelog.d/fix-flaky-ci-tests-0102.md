### Fixed

- **Rainbow Astro: a slew command that the mount does not get is reported in a few seconds, also directly after an AbortSlew** (AlpacaCore, vendor `rainbowastro`): the driver compared the position with the last status poll. After an AbortSlew that poll can be from before the stop, so the driver took the earlier movement as the start of the new slew, and `Slewing` stayed true until the time limit of the slew. The driver now compares with the first position that it reads after the command. The same applies to Park and FindHome.

### Fixed (tests)

- **Two Sky-Watcher tests no longer fail at random on a slow CI machine** (AlpacaCore). The test of a MoveAxis during the stop of a FindHome takes larger clock steps on the way to the time limit, because it took the full 900 s that CI allows. The test of a pulse that does not start waits for the final error.
