### Fixed

- **Telescopes preserve the first motion error when a MoveAxis stop cannot be verified** (AlpacaCore). On SynScan, Slewing now reports the failed landing move before the failure to stop it at the time limit. When both axes reach their time limits and neither stop can be verified, SynScan, Celestron NexStar, Sky-Watcher, iOptron, OnStep, ZWO AM, Bisque and Rainbow Astro report both failures in order. Tested with simulated mounts ([#4194](https://github.com/open-astro/AlpacaBridge/issues/4194)).
