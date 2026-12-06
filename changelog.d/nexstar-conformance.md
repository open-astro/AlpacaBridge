### Breaking changes
- **Celestron NexStar: `IsPulseGuiding` can return `PropertyNotImplemented`** (AlpacaCore, issue #3229): clients polling mounts with `CanPulseGuide=false` previously received false. **After upgrading:** Read `CanPulseGuide` before polling `IsPulseGuiding`.

### Fixed
- **Celestron NexStar: keep the reported altitude within ±90°** (AlpacaCore, issue #3228): reflect the handset's full-turn altitude and rotate azimuth together to preserve the pointing direction.
- **Celestron NexStar: respect the pulse-guide capability in `IsPulseGuiding`** (AlpacaCore, issue #3229): the driver now returns the ASCOM unsupported-property error when pulse guiding is unavailable.
- **Celestron NexStar: retry the initial Slewing sample** (AlpacaCore, issue #3230): a transient missed reply can now recover during Connect, before clients read the cached motion state.
- **Celestron NexStar CGX: reduce first-GoTo right ascension undershoot** (AlpacaCore, issue #3232): seed the CGX handset path with the measured 25-arcsecond lead before the driver has learned from a slew.
- **Celestron NexStar CGX and CGX-L: verify handset-managed cross-pier GoTos** (AlpacaCore, issue #3231): use the handset's normal GoTo from a northern site, validate the target and verify the landing pier side.
