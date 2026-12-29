### Fixed (tests)

- **A Sky-Watcher test no longer fails on a slow sanitizer build** (AlpacaCore). The test allowed 20 ms for each getter while one mount transaction takes 100 ms. DeviceState can need more than 20 ms under the sanitizers, so the limit is now 75 ms.
