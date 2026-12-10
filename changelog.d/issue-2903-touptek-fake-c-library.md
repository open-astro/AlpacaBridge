### Fixed
- **ToupTek and Altair cameras, focusers and filter wheels: SDK names, ids and serial numbers are read only to their array size** (AlpacaCore, issue #2903): the display name and id of each enumerated device, and the camera serial number, were copied from the SDK's fixed char arrays as C strings, so one that fills its array was read past its end; they are now copied up to the first NUL or the array size.

### Added (tests)
- **ToupTek family SDK binding over a fake C library** (issue #2903): `fake_toupcam_c_api.h` fakes the toupcam C API, defined once per brand prefix (`Toupcam_*`, `Altaircam_*`), and `alpacacore_touptek_c_api_tests` and `alpacacore_altair_c_api_tests` run each brand's build of the shared wrapper over it, apart from `alpacacore_tests`, in the shape of the ZWO one (#2878).
