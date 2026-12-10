### Fixed

- **Jackery: no wireless-icon hint for a unit that is only held connected**, Jackery driver. A unit that BlueZ already holds connected sends no fresh advert. If its cached advert has no service data, the scan no longer offers it, so the refusal is the plain not-found text and does not tell the user to check the icon. Covered by `AlpacaCore/tests/test_jackery_bluez_link.cpp`.
