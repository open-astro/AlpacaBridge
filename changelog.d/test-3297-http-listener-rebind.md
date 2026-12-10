### Added (tests)
- **HTTP listener recovery after an accept error** (AlpacaHTTP, issue #3297). Verify that a new client can connect to the same port after the server recreates its listener.
