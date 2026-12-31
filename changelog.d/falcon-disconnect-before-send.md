### Fixed (tests)

- **A Falcon Rotator v2 cancel check no longer depends on timing to be tested** (AlpacaCore). Only the stress test reached the check that cancels a move when a Disconnect lands just before the send, and not in every run. The coverage gate then failed at random. A new test reaches the check in every run.
