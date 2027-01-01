### Fixed

- **The Pegasus Astro Falcon Rotator v2 sends a Halt a second time when the first could not be written** (AlpacaCore). Before, only a Halt with an odd or missing answer was sent again. On a lost link there is no second try.
- **A Falcon Rotator v2 no longer reports a failed move from an earlier connection** (AlpacaCore). A Disconnect that arrived just after a move was sent could leave the move in the driver. The next Connect then judged it, and `IsMoving` could fail.
