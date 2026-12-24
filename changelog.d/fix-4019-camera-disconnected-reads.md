### Breaking changes
- **Cameras: the sensor, frame and readout mode properties need a connection** (AlpacaCore, issue #4019): `SensorName`, `SensorType`, `CameraXSize`, `CameraYSize`, `PixelSizeX`, `PixelSizeY`, `MaxADU`, `HasShutter`, `ExposureResolution`, `BinX`, `BinY`, `MaxBinX`, `MaxBinY`, `NumX`, `NumY`, `StartX`, `StartY`, `ReadoutMode` and `ReadoutModes` now answer with `NotConnected` while the camera is disconnected, during a Connect and after a lost link, as ASCOM asks. Before, many of them gave a stored value or a default. This applies to ZWO, SVBONY, ToupTek, Altair, Player One, iOptron iCAM and GPhoto cameras, to the bin, frame, `HasShutter` and `ExposureResolution` reads of QHY cameras, and to `HasShutter` of the iOptron iGuider camera. The `Can...` properties still answer without a connection. **After upgrading:** if a script reads one of these properties before it connects the camera, connect first.

### Fixed
- **Cameras: writing ReadoutMode 0 while disconnected is refused** (AlpacaCore, issue #4019): the write did nothing and reported success on ZWO, Player One and GPhoto cameras. It now answers with `NotConnected`.
- **GPhoto cameras: writing BinX 1 or BinY 1 while disconnected is refused** (AlpacaCore, issue #4019): the write did nothing and reported success. It now answers with `NotConnected`, as on the other cameras.

### Added (tests)
- **The contract sweep reads the sensor, frame and readout mode properties of every camera before a Connect, during one and after a Disconnect** (AlpacaCore, issue #4019).
