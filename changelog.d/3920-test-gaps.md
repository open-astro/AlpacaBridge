### Breaking changes
- **ZWO EFW: Position raises an error after a move that does not arrive** (AlpacaCore, issue #3920): a wheel that has not reported the commanded slot after 30 s used to read the wrong slot, or -1 with no end. **After upgrading:** a script that polls `Position` must handle the error; the next accepted move or a reconnect clears it.

### Fixed
- **ZWO EFW: Position no longer shows a slot the wheel is only passing** (AlpacaCore, issue #3920): the driver keeps the target of a move, and `Position` reads -1 until the wheel reports that slot. Before, a slot the wheel left or passed could read as the end of the move. A move that has not reported its slot after 30 s now fails, and the error names the target and what the wheel reports; for client scripts, see Breaking changes. The first `Position` after a Connect is answered from a read the Connect made. Not checked on hardware.

### Fixed (tests)
- **ZWO mount clock cases no longer use a destroyed driver** (issue #3920): "a guide pulse popped as the link is lost never runs" and "a stop check whose link is lost reads nothing more" destroyed the driver while the hook that lost the link still used it.

### Added (tests)
- **SynLink, SV241 and Allsky members with no test** (issue #3920): the commands and Actions, the async switch members, the SynLink switch names, Connect and Disconnect in the background, and the sensors the allsky camera does not measure.
- **A reason next to every `[!shouldfail]` test case** (issue #3920): the two ZWO filter wheel cases pass and lose the tag.
