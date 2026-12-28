### Added

- **The Ara app can update all of Ara on the board, AlpacaBridge included, with one tap** (HTTP, packaging): `POST /management/v1/suite/install` now also brings the installed parts to the newest version on `apt.openastro.net`, and `GET /management/v1/suite/status` says for each part whether there is a newer one. Nothing changes while the rig works or the mount tracks. The settings of all three parts are saved first. When an update does not work, or the power goes out during it, the old versions and their settings come back by themselves, as far as the old packages can still be had. See `docs/suite-install.md`.

### Changed

- **The suite install asks about the rig before it repairs a half-finished installation** (packaging): packages that an earlier power cut left half configured are now finished only after the free space and the rig were checked.
