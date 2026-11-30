### Fixed
- **Telescope UTCDate write of 1969-12-31T23:59:59** (AlpacaHTTP, issue #2897): `timegm()` returns -1 for that instant, and the route took the -1 for a failed conversion and answered HTTP 400. A valid date now reaches the driver. `get_time()` reads at most four year digits, so `timegm()` cannot fail.

### Added (tests)
- **AlpacaHTTP device routes** (issue #2897) are covered at the HTTP layer. The cases cover every setter and parameterised method of the telescope, camera, switch, rotator, dome, focuser and observing conditions routes, the list properties, the UTCDate fraction parsing, the sensor-name sources, filter names refused with 400, and each dispatcher's NotImplemented fallback. The cases also cover the JSON ImageArray size bound and the empty or garbled ClientTransactionID. The dead telescope GET arms in the read/write block and the dead ImageBytes format branches are gone.
