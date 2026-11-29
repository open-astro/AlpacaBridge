### Breaking changes

- **Telescopes: CommandBool with raw=false returns the mount's answer, and a CommandBlind read waits for its reply** (AlpacaCore, issue #2858): on the iOptron, OnStep, Celestron NexStar and SynScan drivers, `CommandBool` with `raw=false` used to return true without reading the reply; it now returns true only when the mount answers `1`. A `CommandBlind` read used to return at once; it now waits for the reply, and fails with the reply timeout when the mount does not answer. **After upgrading:** a script that relied on `CommandBool(raw=false)` always being true gets the real answer; send a command whose answer it does not need with `CommandBlind`.

### Fixed

- **Telescopes: a raw read no longer leaves its reply for the next command** (AlpacaCore, issue #2858): on the iOptron, OnStep, Celestron NexStar and SynScan drivers, `CommandBlind` sent an allowed read blind, so a reply that came after the short drain was read as the answer to the next command, and `CommandBool` with `raw=false` sent blind and did not read the reply. `CommandBlind` now sends a read as an exchange and drops the reply, as the ZWO AM driver does since #2818, and `CommandBool` reads its reply whatever `raw` says; for the client-visible change, see Breaking changes.
