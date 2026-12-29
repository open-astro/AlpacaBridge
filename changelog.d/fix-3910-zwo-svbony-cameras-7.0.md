### Fixed
- **SVBONY camera: a removed camera is noticed by control and serial reads** (AlpacaCore, issue #3910): when the SDK said the camera was closed or removed, a read of Gain, Offset, CCDTemperature, CoolerOn or another control answered only "Failed to get control value", and `Connected` stayed true. Now such a read drops the link: `Connected` reads false and the members answer `NotConnected` with the reason. A camera that goes away while Connect reads its serial number fails that Connect. Every other failed read answers as before. Tested with a fake SDK only: no SVBONY camera was available, so it is not known if a pulled cable makes the real SDK give these codes.

### Added (tests)
- **SVBONY control and serial reads on a closed or removed camera** (issue #3910): one case over the fake SVBONY C library.
