### Fixed
- **ZWO: SDK names are read only to their array size** (AlpacaCore, issue #2878): the camera, control, EAF, EFW and CAA names and the CAA type were copied from the SDK's fixed char arrays as C strings, so a name that fills its array was read past its end; they are now copied up to the first NUL or the array size.
- **ZWO camera: an unnamed bayer pattern or exposure status is read safely** (AlpacaCore, issue #2878): a value the SDK header does not name was loaded as the C++ enum (undefined behaviour); the wrapper now reads the SDK's int, so it maps to no bayer pattern and a failed exposure as intended.

### Added (tests)
- **ZWO SDK wrappers over a fake C library** (issue #2878): `fake_zwo_c_api.cpp` fakes the ASI camera, EAF, EFW and CAA C APIs, and `alpacacore_zwo_c_api_tests` runs the four wrappers over it, apart from `alpacacore_tests`; the shape the other vendor libraries follow is in the testing instructions.
