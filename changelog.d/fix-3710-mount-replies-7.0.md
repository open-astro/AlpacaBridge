### Fixed
- **Celestron NexStar: a leftover reply is no longer read as the answer to the next command** (AlpacaCore, issue #3710): a hand controller reply has no command name in it. A reply that was sent twice, or that came after its command had timed out, stayed in the input and answered the next command, and each later answer was then one command behind. The driver now drops everything that is already in the input before it sends a command, also before a command that waits for no answer and before the stops that a Disconnect sends. Nothing changes on a link that works. A late reply that arrives after the next command was sent can still be read as its answer. Tested with a simulated hand controller over serial and TCP, not on a real mount.

### Added (tests)
- **Repeated replies on the NexStar link** (issue #3710): three Celestron NexStar wrapper cases over serial and TCP.
