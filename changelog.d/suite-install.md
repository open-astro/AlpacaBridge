### Added

- **AlpacaBridge can install the missing Ara parts** (HTTP, packaging): the Ara app can ask a board that has only AlpacaBridge to install Ara Server and Ara Guider from `apt.openastro.net`, through `GET /management/v1/suite/status`, `POST /management/v1/suite/check` and `POST /management/v1/suite/install`. A fixed root unit downloads everything first, never upgrades AlpacaBridge, Ara Server or Ara Guider, never removes a package, and checks at the end that every part answers. See `docs/suite-install.md`.
