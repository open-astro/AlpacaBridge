### Added

- **Rainbow Astro RST/MC mounts** (AlpacaCore, new vendor `rainbowastro`): a Telescope driver for the Rainbow Astro RST-135, RST-135E, RST-150H, RST-300, RST-400, RST-1500, RST-2000F and MC700GEII (home sensor, Find Home) and the MC200GE, MC300GE, MC500GE, MC700GE and MC1300GE, over the mount's USB serial port (115200 8N1) or its WiFi access point (192.168.5.1:7100), written from the Rainbow protocol summary in `AlpacaCore/external/RainbowAstro/RST-protocol.md`. Auto-Detect asks the FTDI USB serial ports for the firmware version (after a SynScan hand controller check) and otherwise tries the access point at connect time; firmware older than 200625 is refused at Connect with a message naming the version. GoTo, Sync, Alt/Az GoTo, MoveAxis on both axes (one continuous rate range per axis, written into the mount's speed presets and restored when the move ends), PulseGuide, sidereal/lunar/solar tracking, a host-side Park to a configurable altitude and azimuth, SetPark for the server run, mechanical SideOfPier, and the mount's own clock and site. The model is chosen in the web UI form (the mount does not report it). Fake evidence only: not yet validated on hardware.

### Changed

- **The ZWO mount's network endpoint claim is shared** (AlpacaCore): the claim that stops two entries of this server from opening one mount address moved to `util/network_endpoint_claim.h`, unchanged for ZWO, and the Rainbow Astro driver uses it too, so a ZWO entry and a Rainbow Astro entry on one address also exclude each other.

### Added (tests)

- **Rainbow Astro mount cases** (AlpacaCore, AlpacaHTTP): the catalog schema, factory and config round trip, the web form fields and payloads, the vendors-off refusal text and the mount connection-type rules for the new `rainbowastro` telescope.
