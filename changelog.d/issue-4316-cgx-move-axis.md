### Added
- **Celestron CGX: MoveAxis on the native driver** (AlpacaCore, AlpacaHTTP, issue #4316): the CGX over USB or WiFi now moves either axis at up to 4 degrees per second, so clients can request motor speeds for polar alignment and manual movement. Run FindHome first. The mount's settings form gains the **MoveAxis time limit**, which stops a move that a client forgot.
