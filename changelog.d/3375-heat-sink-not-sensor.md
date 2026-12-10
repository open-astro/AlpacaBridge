### Fixed

- **ZWO, SVBONY and ToupTek (and Altair) cameras: HeatSinkTemperature no longer reports the sensor temperature**, ZWO, SVBONY and ToupTek camera drivers, issue #3375. The three drivers answered `HeatSinkTemperature` with the CCD reading, so a cooled camera at a -10 C setpoint reported -10 C as its ambient temperature. None of the three SDKs has a heat-sink or ambient reading, so the property now raises `PropertyNotImplemented` once connected (`NotConnected` first while disconnected), as QHY has done since #773, and `DeviceState` leaves it out. Covered by `<Vendor> Camera Driver - HeatSinkTemperature is not the sensor temperature` in `AlpacaCore/tests/test_zwo_camera.cpp`, `test_svbony_camera.cpp` and `test_touptek_camera.cpp` on fake SDKs; not tested on hardware; for clients that read the value, see Breaking changes.

### Breaking changes

- **ZWO, SVBONY and ToupTek (and Altair) cameras: HeatSinkTemperature raises PropertyNotImplemented** (AlpacaCore, issue #3375). A client that read a number from `HeatSinkTemperature` on these cameras now gets `PropertyNotImplemented`, and `DeviceState` no longer lists the property. The old number was the sensor temperature, not the heat sink. **After upgrading:** read `CCDTemperature` for the sensor temperature; treat `HeatSinkTemperature` as not available on these cameras.
