### Breaking changes
- **Auto-detect can select a different accessory** (AlpacaCore, issue #3580). A newly visible raw USB port can precede a raw ACM port. **After upgrading:** If you have multiple devices of one model, check the SVBONY SV241 and Deep Sky Dad flat panel indices and the first available Celestron dew heater before operating them.

### Changed
- **SVBONY SV241, Celestron Smart DewHeater Controller 2x and Deep Sky Dad flat panels use the shared serial scan** (AlpacaCore, issue #3580). All three check numbered USB and ACM ports beyond 9. The dew heater and flat panel also find matching USB ports without a by-id link. The shared scan logs one match per device under each driver's existing log tag. The dew heater scan logs firmware at DEBUG. For existing configurations, see Breaking changes.
