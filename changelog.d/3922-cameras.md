### Breaking changes
- **ToupTek and Altair cameras: a set point at or below -273 °C is refused** (AlpacaCore, issue #3922): `SetCCDTemperature` raises `InvalidValue` for it, and both `SetCCDTemperature` members raise `PropertyNotImplemented` on a camera whose cooler cannot be switched. **After upgrading:** a client that wrote -273 to get the default target of the camera must write the temperature that it wants.
- **Remote Alpaca camera: a SubExposureDuration of 0 is refused** (AlpacaCore, issue #3922): it raises `InvalidValue`, as the ASCOM standard requires, and is not sent to the other server. **After upgrading:** a client that wrote 0 must write a duration greater than 0.

### Changed
- **QHY cameras: the set point can change during an exposure** (AlpacaCore, issue #3922): `SetCCDTemperature` was refused with `InvalidOperation`. The driver now keeps the value and sends it to the camera after the exposure.
- **ToupTek and Altair cameras: cooler settings wait for the end of the exposure** (AlpacaCore, issue #3922): `CoolerOn` and `SetCCDTemperature`, read or written, sent USB commands during an exposure, which can lose the frame. A read now gives the known value, and a write is sent after the exposure. If the camera then refuses it, the next read of that property raises the error.

### Fixed
- **ToupTek and Altair cameras: IsPulseGuiding does not miss a new pulse** (AlpacaCore, issue #3922): a read that ran at the same time as a new PulseGuide could report the new pulse as finished.
- **ToupTek and Altair cameras: CoolerPower is 0 when the cooler is off** (AlpacaCore, issue #3922): after a switch-off during an exposure the old power was served.
- **ToupTek, Altair, Player One and QHY: a Disconnect sent just after a Connect clears a lost link** (AlpacaCore, issue #3922): the camera, focuser, filter wheel and thermal switch drivers of ToupTek, the camera, filter wheel and thermal switch drivers of Player One, and the QHY camera driver dropped both requests and kept the old loss reason. The ToupTek camera could also keep the lost camera open.
- **Player One cameras: a camera reconnects after a replug while its thermal switch is connected** (AlpacaCore, issue #3922): the camera shared the dead connection of the switch. It now opens the camera again, and the heater and the fan go back to the defaults of the camera. Not checked on hardware.
- **Player One cameras: a Connect waits for the exposure of a link lost at the same moment** (AlpacaCore, issue #3922): it could close the camera while the old image download still used it.

### Changed (docs)
- **Which cameras have CoolerPower, and why a reading is old** (issue #3924): the instruction files and comments say it for each driver.

### Added (tests)
- **Camera cases for issue #3922**: each fixed item has a case that fails without the fix.
