### Fixed
- **ToupTek and Altair cameras: a temperature read during a Disconnect answers `NotConnected`** (AlpacaCore, issue #3924): `CCDTemperature` and `CoolerPower` could answer `InvalidOperation` and name an exposure while the camera was disconnecting.
