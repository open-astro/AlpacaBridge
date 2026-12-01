### Added (tests)
- **iOptron mount tracking rates and read commands** (AlpacaCore, issue #2884). Check the custom tracking-rate multiplier on the wire and verify the CommandString reply for both Raw settings.
- Reject iOptron guide-rate replies with trailing garbage in either numeric field or extra bytes after both axes.
