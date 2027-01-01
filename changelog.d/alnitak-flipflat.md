### Added

- **Alnitak flat panels and dust covers** (AlpacaCore and AlpacaHTTP, new vendor `alnitak`): a CoverCalibrator driver for devices that use the Alnitak serial commands, such as the DIY ArduinoFlatBox. Brightness runs from 0 to 255, and the driver offers only what the device has: a light, a cover or both. Set the serial port by hand, or let auto-detect look at genuine Arduino boards. The port stays reserved after a Disconnect, because opening it again restarts many Arduino boards. The commands have no way to stop a moving cover, so HaltCover is not implemented. Not tested on a real panel yet, including Optec's Flip-Flat and Flat-Man.

### Fixed

- **Deep Sky Dad flat panels and PrimaLuceLab ALTO**: a cover move no longer reads as failed when the device misses a status reply or two just after the move starts.
