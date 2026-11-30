### Fixed
- **QHY integrated filter wheel: a negative slot is refused** (AlpacaCore, issue #2899): the SDK wrapper's `move_cfw` checked only the upper end of the single-digit CFW protocol, so a negative slot sent a non-digit order byte; it now throws `InvalidValue` for any slot outside 0-9 before calling the SDK. The filter wheel driver already refused negative slots, so no client could reach it.

### Added (tests)
- **QHY SDK wrapper over a fake C library** (issue #2899): a fake of `qhyccd.h` linked in place of libqhyccd runs every line of `qhy_sdk_wrapper.cpp` without hardware, including the one-shot SDK resource, the shared handle count and the SDK result mapping.
