### Changed
- **Guard telescope MoveAxis starts** (AlpacaCore, issue #3632). SynScan checks that it sent the rate before it confirms a jog. Tests cover a skipped SynScan command and a guide pulse while Bisque waits for the start reply.
