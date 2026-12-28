### Fixed
- **ToupTek and Altair cameras: a temperature read during a Disconnect answers `NotConnected`** (AlpacaCore, issue #3924): `CCDTemperature` and `CoolerPower` could answer `InvalidOperation` and name an exposure while the camera was disconnecting.

### Changed (tests)
- **The server stop test no longer depends on the speed of the machine** (AlpacaHTTP, issue #3918): on a slow sanitizer run its half request reached the header limit of 10 s before the stop.
