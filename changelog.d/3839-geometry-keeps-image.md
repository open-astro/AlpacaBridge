### Fixed
- **ZWO, Player One, ToupTek and Altair cameras: a Bin, NumX, NumY, StartX or StartY write no longer throws away the last image** (AlpacaCore, issue #3839): after an exposure, a geometry write made `ImageReady` false and `ImageArray` raise `InvalidOperation`, so a client that set up its next frame before it downloaded the last one lost that image. The image now stays readable, at the dimensions it was taken with, until the next StartExposure. The iOptron iCAM, which is the Player One driver, is fixed with it. A geometry write during an exposure is still refused.

### Added (tests)
- **A shared check that a geometry write keeps the last image** (AlpacaCore contract sweep, issue #3839): it runs on every camera driver's fake. It fails on the ZWO, Player One, iCAM, ToupTek and Altair drivers before this change.
