### Fixed
- **Celestron NexStar: `Tracking` set to false during an AbortSlew of a Park stays off** (AlpacaCore, issue #4115): the driver sent the command at the same time as AbortSlew gave back the tracking that the Park had stopped. The mount could then track after the client had turned tracking off. The two commands now go out one after the other, and the client's command wins.
