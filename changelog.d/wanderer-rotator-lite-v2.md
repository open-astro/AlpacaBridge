### Added

- **WandererRotator Lite V2** (AlpacaCore): the WandererAstro rotator driver now moves a Lite V2, with its own scale of 1199 steps per degree, and names it. Before, it connected as "WandererAstro Rotator" and every move was refused. The scale was checked on a unit, and ConformU passed on it with 0 errors and 0 issues. The first Lite and the Pro still connect without moving.

### Fixed

- **WandererRotator with firmware 20261025: moves past the unit's zero are no longer refused** (AlpacaCore): this firmware only turns from 0 to 360 degrees of its zero, and the driver now stays inside that. Before, about half of all angles could fail with "position limit reached". Older firmware keeps its travel of 185 degrees either way.

### Added (tests)

- **WandererRotator Lite V2 moves over the fake** (AlpacaCore): the step count on the wire, both angle formats, a wound-up unit, and which versions have a known scale.
