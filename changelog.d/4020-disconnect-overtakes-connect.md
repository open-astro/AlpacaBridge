### Fixed

- **A Disconnect that overtakes the Connect of a lost device now takes effect in every driver**, issue #4020. A client that sends Connect to a device whose link was lost, and then Disconnect before that Connect ran, ended disconnected, but LinkFault kept the reason of the loss, and an SVBONY camera could keep its dead handle open. `AsyncConnectable` now runs that Disconnect at the end of the connect task, so the reason goes and the handle is closed. The iOptron, PrimaLuceLab and Remote Alpaca drivers no longer try the lost device first. This replaces the change of issue #3922 in the ToupTek, Altair, Player One, QHY and Jackery drivers, which did the same in each driver.
- **ToupTek and Altair cameras: CoolerOn and SetCCDTemperature read the camera again after a refused write**, issue #4020. When a write that waited for the end of an exposure had failed, and the next write was refused too, the two properties kept raising the older failure.
- **PrimaLuceLab ARCO: the Description fits the 64 characters ASCOM allows**, issue #4020. It now reads `PrimaLuceLab ARCO rotator on ESATTO (/dev/ttyUSB0), SN ...`, and a part that does not fit is left out.

### Added (tests)

- **The contract sweep loses the link of every fake-backed device and lets a Disconnect overtake the Connect**, issue #4020. The roster guard fails when a new device is in no list. For the devices with a polled state, a second case lets a getter find the loss before the poll does.
