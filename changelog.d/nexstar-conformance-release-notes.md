### Breaking changes
- **Celestron NexStar: cross-pier GoTos can return `InvalidOperation`** (AlpacaCore, issue #3231): equatorial mounts such as AVX, CGEM and CGE Pro no longer accept a GoTo across the meridian through motor pass-through. CGX and CGX-L support a handset-managed cross-pier GoTo at a northern site for a target at or above the horizon. **After upgrading:** Plan NexStar GoTos on the current pier side unless the mount and site support the handset-managed move.
- **Celestron NexStar: cross-pier Park can return `InvalidOperation`** (AlpacaCore, issue #3231): Park rejects the move on all models when the saved target and current position are known to be on opposite pier sides. **After upgrading:** Start Park from the saved position's pier side or save a park position on the current side.
- **Celestron NexStar: enabling tracking during the final Park transition can return `InvalidWhileParked`** (AlpacaCore, issue #3233): the driver rejects tracking enable once Park stops tracking, even before `AtPark` becomes true. **After upgrading:** Wait for `Unpark` before enabling tracking again.

### Fixed
- **Celestron NexStar: seed right ascension compensation by mount model** (AlpacaCore, issue #3232): the initial lead is 25 arcseconds for CGX, 27 arcseconds for CGX-L and zero for other NexStar mounts. The driver can still learn an offset from subsequent GoTos.
