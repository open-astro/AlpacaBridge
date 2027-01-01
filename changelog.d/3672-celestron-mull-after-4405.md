### Added (tests)

- **Four mutations of the Celestron drivers that the weekly mutation run would still report or accept** (AlpacaCore, issue #3672). A new CGX case checks that an expired MoveAxis time limit never stops the move that replaced its own. The pending AbortSlew case now has tracking on, and the settle case checks that a site write is refused. A new NexStar case checks AbortSlew of a mount at rest. The Mull baseline drops one entry, because a test now kills its mutation.
