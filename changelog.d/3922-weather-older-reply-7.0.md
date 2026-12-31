### Fixed
- **WeeWX and OpenWeather: an older reading no longer replaces a newer one** (AlpacaCore, issue #3922): when a client's `Refresh` and the driver's own poll read the feed at the same moment, the reply that arrived last was kept, also when it was the older one. The old values then stayed until the next poll (15 minutes with the default WeeWX setting). The driver now keeps the reply of the read that started last. Tested with fake feeds.

### Added (tests)
- **Refresh and poll at the same moment** (issue #3922): one test case for each of the two drivers runs polls inside a slow `Refresh`.
