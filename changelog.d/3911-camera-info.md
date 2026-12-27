### Breaking changes
- **ZWO, QHY, ToupTek, Altair, SVBONY and GPhoto cameras: `SensorName` is empty** (issue #3911): it returned the camera model. Clients that write it to the image header, or that match a sensor by it, get no name. **After upgrading:** read the camera model from `Name`, and set the sensor name in the client if it needs one.
- **iOptron iGuider: `ElectronsPerADU` and `FullWellCapacity` raise `PropertyNotImplemented`** (issue #3911): they returned 1.28 and 14500 at every gain. **After upgrading:** set the e-/ADU in the client if it needs a value.
- **GPhoto cameras: the sensor size and frame properties raise an error until the size is known** (issue #3911): `CameraXSize`, `CameraYSize`, `NumX`, `NumY`, `StartX`, `StartY`, `MaxADU` and `SensorType` raise `InvalidOperation` on a connected camera whose size is not known yet (mirror lock-up on, or a failed first capture), and `NotConnected` while disconnected. They answered 0, 65535 or RGGB. **After upgrading:** take one exposure first if a client refuses such a camera; the size is then known.

### Fixed
- **Cameras: `SensorName` no longer returns the camera model** (AlpacaCore, issue #3911): ASCOM asks for the sensor part, or an empty string when it is not known. The ZWO, QHY, ToupTek, Altair, SVBONY and GPhoto SDKs name only the camera. Player One keeps the sensor name its SDK gives. For clients that use the old value, see Breaking changes.
- **ToupTek and Altair: an odd `StartX` or `StartY` starts at the requested pixel** (AlpacaCore, issue #3911): the frame started one pixel early, which swapped the Bayer colours and moved a guide subframe.
- **ToupTek and Altair: the first exposure after a reconnect sends the binning and the frame** (AlpacaCore, issue #3911): while the thermal switch kept the camera open, the camera could still run the last session's settings, and the exposure failed. Not checked on hardware.
- **QHY: Connect sets readout mode 0** (AlpacaCore, issue #3911): while the integrated filter wheel kept the camera open, the camera could stay in another mode with `ReadoutMode` at 0. Not checked on hardware.
- **QHY: a cooler that could not be turned off is reported** (AlpacaCore, issue #3911): the driver sends the write up to three times. If all fail, `CoolerOn` raises an error until the next `CoolerOn` write or a reconnect. It read false while the cooler kept its power.
- **iOptron iGuider: no fixed `ElectronsPerADU` and `FullWellCapacity`** (AlpacaCore, issue #3911): the figures did not follow the gain; see Breaking changes.
- **GPhoto: no placeholder sensor size, and a subframe set before the first frame is kept** (AlpacaCore, issue #3911): the first frame replaced the client's subframe with the full sensor. For the properties that now raise an error, see Breaking changes.
- **remotealpaca camera: the limits follow a readout mode, fast readout or bin write** (AlpacaCore, issue #3911): `MaxADU`, `MaxBinX`, `MaxBinY`, the sensor size and the gain, offset and exposure limits stayed at their Connect values.

### Added (tests)
- **Camera information cases** (issue #3911): a contract sweep case that no camera returns its model as `SensorName`, and cases for each fix above.
