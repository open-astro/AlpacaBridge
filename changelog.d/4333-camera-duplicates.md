### Fixed
- **ToupTek and Altair cameras reject duplicate serial numbers when you save settings** (AlpacaCore, issue #4333). At startup, the first registered camera of each brand with a given serial number keeps it. The bridge clears the serial and model on later duplicates and warns you to check their camera indexes before connecting.
