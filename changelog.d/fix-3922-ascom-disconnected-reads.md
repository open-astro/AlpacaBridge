### Breaking changes
- **Cameras without a guide port: IsPulseGuiding raises PropertyNotImplemented** (AlpacaCore, issue #3922): it answered false. This affects a connected camera whose CanPulseGuide is false: every DSLR, the iOptron iGuider, a ZWO, QHY, SVBONY, ToupTek, Altair, Player One or iOptron iCAM camera with no ST-4 port, and a Remote Alpaca camera whose upstream cannot pulse guide. **After upgrading:** if a client shows this error, have it read CanPulseGuide first, or guide through the mount.

### Changed
- **Cameras: IsPulseGuiding follows CanPulseGuide** (AlpacaCore, issue #3922): ASCOM asks for PropertyNotImplemented where CanPulseGuide is false, and DeviceState then leaves IsPulseGuiding out. A camera with a guide port works as before. For cameras without one, see Breaking changes.

### Fixed
- **Weather devices: SensorDescription answers while disconnected** (AlpacaCore, issue #3922): ASCOM asks for this, and the Allsky, WeeWX, OpenWeather, PrimaLuceLab ECCO and Remote Alpaca devices raised NotConnected. A sensor the device has now gives its description, and one it does not have raises PropertyNotImplemented. WeeWX, OpenWeather and Remote Alpaca learn their sensors at Connect, so before the first Connect those still raise NotConnected.

### Added (tests)
- **SensorDescription while disconnected** (issue #3922): one case for each weather driver and one contract sweep case over all of them.
- **IsPulseGuiding without a guide port** (issue #3922): one case for each camera driver, two for Remote Alpaca and one contract sweep case for each camera.
