### Fixed

- **WandererAstro SFW and iOptron iEFW filter wheels: a move that never arrives now fails instead of reading "moving" forever** (AlpacaCore, issue #3469). On the 7.0 rig an SFW36S with its 12 V unplugged accepted a move, never turned, and kept reporting its old slot, so `Position` read -1 for minutes and a client would wait until its own timeout. A move that has not reached its slot within 30 s now makes `Position` raise an error naming the slot it was sent to and the slot the wheel still reports (for the SFW, with a hint to check its 12 V power) until the next move or a reconnect. The iEFW, which holds -1 the same way, gets the same deadline.

### Added (tests)

- **SFW and iEFW: a move that never arrives fails after 30 s, and the next move or a reconnect clears it** (issue #3469).
