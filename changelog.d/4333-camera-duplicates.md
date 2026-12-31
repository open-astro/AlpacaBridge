### Breaking changes
- **A saved ToupTek or Altair camera that failed to register can block a new assignment of its serial number** (AlpacaCore, issue #4333). **After upgrading:** Correct or remove the failed entry before assigning its serial number to a different camera of the same brand. A working camera can keep its serial on edit.

### Fixed
- **ToupTek and Altair cameras reject duplicate serial numbers when you save settings** (AlpacaCore, issue #4333). At startup, the first registered camera of each brand with a given serial number keeps it. The bridge clears the serial and model on later duplicates and warns you to check their camera indexes before connecting. For entries that failed to register, see Breaking changes.
