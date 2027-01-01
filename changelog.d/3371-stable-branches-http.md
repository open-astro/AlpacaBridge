### Changed (tests)

- **The last two HTTP server branches that only some CI runs took are now covered in every run** (AlpacaHTTP): one new test case stops the discovery listener during a receive, and one closes a connection whose peer keeps sending. No server behaviour changes (#3371).
