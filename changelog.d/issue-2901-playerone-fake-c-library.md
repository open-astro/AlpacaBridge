### Fixed
- **Player One SDK identity strings** (AlpacaCore, issue #2901) are read within the SDK field widths, including full-width camera and wheel names, serials, camera custom IDs and sensor names.

### Added (tests)
- **Player One camera and Phoenix wheel SDK wrappers** (issue #2901) run against fake C libraries that exercise every wrapper line without hardware.
