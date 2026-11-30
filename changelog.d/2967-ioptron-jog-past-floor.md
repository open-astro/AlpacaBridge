### Fixed
- **iOptron: a jog the altitude floor stopped cannot start again the same way** (AlpacaCore, issue #2967): after the MoveAxis floor (issue #2770) stopped a jog below the mount's `:GAL#` altitude limit, a new MoveAxis on that axis in the same direction ran about two more polls lower before the floor stopped it again, so each press of the same arrow took the tube further down. That restart is now refused with InvalidOperation while the altitude is below the limit (DriverException when the mount's position is not known); the other direction runs, so the tube can be brought back up.

### Added (tests)
- **iOptron jog restart after a floor stop** (issue #2967): three fake-mount cases.
