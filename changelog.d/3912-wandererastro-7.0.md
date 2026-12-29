### Fixed
- **WandererAstro SFW filter wheel: a move back to the starting slot waits for the wheel** (AlpacaCore, issue #3912): when a client selected another slot and then the first slot again before the wheel arrived, `Position` gave that slot at once, although the wheel still turned. The wheel sends no status while it moves, and the driver read the last status from before the command. An exposure could start through a moving wheel. `Position` now stays -1 until the wheel sends a status that began after the command. One move at a time works as before. Tested with a simulated wheel only, not on hardware.

### Added (tests)
- **WandererAstro cases** (issue #3912): a move back to the starting slot, and a second select of a slot the wheel has reached.
