### Fixed

- **GPhoto detects an idle camera leaving USB** (AlpacaCore). When Linux exposes the camera's USB address, the driver checks for removal and reconnection once per second without waking the camera. Tested with simulated cameras. See Breaking changes ([#4247](https://github.com/open-astro/AlpacaBridge/issues/4247)).

### Breaking changes

- **GPhoto can now report a disconnected camera before the next exposure.** This applies after a cable pull or a power-off that removes the camera from USB, even if the camera returns before the next check. **After upgrading:** Restore the USB connection and call Connect before using the camera again ([#4247](https://github.com/open-astro/AlpacaBridge/issues/4247)).
