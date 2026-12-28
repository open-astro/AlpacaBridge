### Added (tests)
- **Device registration replies** (AlpacaHTTP, issue #4184). Tests check the HTTP status, Alpaca error number and message for each registration outcome. They also verify that changing a device number cannot reuse a required secret from the original number.
