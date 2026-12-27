### Fixed
- **Software update unit description** (packaging, issue #3807): `alpacabridge-update.service` now describes itself as `apt-get install --only-upgrade alpacabridge`, the command its helper runs, instead of "apt upgrade", which would upgrade every package on the board. Same correction as issue #3561 made in the docs; `systemctl status` and the journal show the new text.
