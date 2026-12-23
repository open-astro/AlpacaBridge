### Fixed
- **Weather devices: SensorDescription answers while disconnected** (AlpacaCore, issue #3922): ASCOM asks for this, and the Allsky, WeeWX, OpenWeather, PrimaLuceLab ECCO and Remote Alpaca devices raised NotConnected. A sensor the device has now gives its description, and one it does not have raises PropertyNotImplemented. WeeWX, OpenWeather and Remote Alpaca learn their sensors at Connect, so before the first Connect those still raise NotConnected.

### Added (tests)
- **SensorDescription while disconnected** (issue #3922): one case for each weather driver and one contract sweep case over all of them.
