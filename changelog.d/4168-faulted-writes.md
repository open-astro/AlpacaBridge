### Breaking changes
- **Commands can fail while Connected remains true** (AlpacaCore, issue #4168). A communications fault now blocks Player One and ToupTek thermal switch writes, Phoenix and AFW filter wheel moves, and AAF Move and SetZero. **After upgrading: wait for a successful status read before retrying, or reconnect if the link is lost.**

### Fixed
- **Player One and ToupTek report the same communications fault on reads and writes** (AlpacaCore, issue #4168). The drivers refuse commands before contacting the device or queuing a wheel move. AAF Halt remains available. See Breaking changes for retry guidance.
