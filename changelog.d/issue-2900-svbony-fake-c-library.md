### Fixed
- **SVBONY camera: SDK names and the firmware version are read only to their array size** (AlpacaCore, issue #2900): the camera name and serial, the control names and descriptions, and the firmware version were copied from the SDK's fixed char arrays as C strings, so one that fills its array was read past its end; they are now copied up to the first NUL or the array size.
- **SVBONY camera: an unnamed bayer pattern is read safely** (AlpacaCore, issue #2900): a pattern the SDK header does not name was loaded as the C++ enum (undefined behaviour); the wrapper now reads the SDK's int, so it maps to no bayer pattern as intended.

### Added (tests)
- **SVBONY SDK wrapper over a fake C library** (issue #2900): `fake_svbony_c_api.cpp` fakes the SVBONY camera C API, and `alpacacore_svbony_c_api_tests` runs the wrapper over it, apart from `alpacacore_tests`, in the shape of the ZWO one (#2878).
