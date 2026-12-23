### Added (tests)

- **OnStep weekly mutation checks** (AlpacaCore, issue #3546). The weekly job now checks the telescope, focuser, rotator, switch and shared protocol. New fake controller cases check command replies, link loss and reconnects. Two tests now reproduce adapter changes and loss during tracking restore under load.
