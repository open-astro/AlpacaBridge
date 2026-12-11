### Fixed
- **ToupTek AFW filter wheel: a move that never lands is reported as failed** (AlpacaCore, issue #3420): the wheel can drop a move sent right after a reconnect, and `Position` then read -1 (moving) for ever, so a client waited without an error. A move that has not landed after 15 s now makes `Position` raise an error that says to disconnect and connect the wheel, until the next move or a reconnect. The dropped move itself is in the wheel or ToupTek's SDK and is not fixed.

### Added (tests)
- **ToupTek AFW stuck-move cases** (issue #3420): six `[stuck-move]` cases over `FakeToupTekSDK::wheel_dropped_moves`.
