### Changed
- **ToupTek SDK updated to 20261205** (ToupTek camera, focuser, filter wheel and thermal switch drivers, issue #4119): `toupcamsdk` 60.31488.20260519 is replaced by 62.33366.20261205 (header, arm64 library and udev rules). ToupTek offers this version as a beta. The new udev rules also open the `hidraw` nodes of ToupTek devices.

### Fixed
- **Newer ToupTek AFW filter wheels are detected** (ToupTek filter wheel, issue #4119): the wheel with USB id `0547:bf11` was not in the device list of the old SDK, so the driver could not find it.
- **A ToupTek CAA does not take a camera index** (ToupTek camera, issue #4119): the new SDK marks the CAA with its own flag, and the camera list leaves it out as it does filter wheels and focusers.
