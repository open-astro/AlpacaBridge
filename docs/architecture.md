# Architecture

AlpacaBridge is a complete ASCOM Alpaca server for Linux, built from two main components:

- **AlpacaCore** — vendor-neutral C++ driver library implementing ASCOM Alpaca device models
- **AlpacaHTTP** — HTTP server that translates REST/JSON requests into AlpacaCore calls and serves the web management UI

## System layers

```
+---------------------------+
|        Web Browser        |  <- Management UI (port 6800)
+------------+--------------+
             |
             | HTTP/JSON
             v
+---------------------------+
|        AlpacaHTTP         |  <- HTTP server, router, config,
|  (router, web UI, config) |     Alpaca discovery
+------------+--------------+
             |
             | C++ method calls
             v
+---------------------------+
|        AlpacaCore         |  <- Device driver library
|  (drivers, wrappers,      |     (no server)
|   device registry)        |
+------------+--------------+
             |
             | Vendor SDK / serial / network
             v
+---------------------------+
|    Vendor SDKs & Hardware |
|    (external/)            |
+---------------------------+
```

## AlpacaCore

AlpacaCore is a **protocol-level library** that:

- Implements Alpaca device behavior and state machines
- Contains **no server**: no inbound connection accepted, no router or inbound request parsing; an outbound client inside a vendor wrapper is that vendor's wire protocol, and a wrapper may receive a vendor's discovery broadcast to a deadline, sending nothing ([decision 0023](decisions/0023-outbound-clients-in-vendor-wrappers.md))
- Exposes a clean C++ API that higher-level servers use
- Follows the [ASCOM Alpaca API specification](https://ascom-standards.org/api/)

### Design principles

- **Vendor neutrality** — core code contains no vendor dependencies; vendor SDKs are isolated in `external/` and `src/vendors/`; vendor-specific code is behind CMake build options
- **Three-layer driver architecture** — interface -> wrapper -> implementation (see below)
- **Standard library only in core** — no vendor headers leak into public API
- **Platform-specific code in CMake** — not in C++ source
- **Thread-safe, no global mutable state** — all state is instance-local

### Device driver interfaces

AlpacaCore defines pure virtual interfaces for all ASCOM device types:

| Interface | Header |
|-----------|--------|
| Camera | `camera_driver.h` |
| CoverCalibrator | `covercalibrator_driver.h` |
| Dome | `dome_driver.h` |
| FilterWheel | `filterwheel_driver.h` |
| Focuser | `focuser_driver.h` |
| ObservingConditions | `observingconditions_driver.h` |
| Rotator | `rotator_driver.h` |
| SafetyMonitor | `safetymonitor_driver.h` |
| Switch | `switch_driver.h` |
| Telescope | `telescope_driver.h` |

All interfaces inherit from `AlpacaDriver` which provides device information, connection state, and the common Alpaca device API.

### Three-layer driver architecture

#### Layer 1: Pure virtual interface

**Location**: `include/alpacacore/<device>_driver.h`

- Public API that all drivers implement
- Inherits from `AlpacaDriver` base class
- No vendor dependencies

#### Layer 2: SDK/Protocol wrapper

**Location**: `include/alpacacore/vendor/<vendor>/<vendor>_sdk_wrapper.h` or `<vendor>_protocol_wrapper.h`

- Clean C++ interface wrapping vendor SDKs or serial/network protocols
- Isolates SDK dependencies from core code
- Only place where vendor SDK headers are included

Drivers that talk to hardware via a vendor C library use an **SDK wrapper** (QHY, Player One, SVBONY, Altair, gphoto; ZWO and ToupTek for their cameras/focusers). Drivers that talk over serial, network, or GPIO use a **protocol wrapper** (iOptron, SynScan, Celestron, Losmandy Gemini; ZWO for the AM mount and ASIAIR power Switch; ToupTek for the StellaVita Switch; QHY for the Q-Focuser and the standalone CFW3 filter wheel; SVBONY for the SV241 Pro and the SV242). ZWO, ToupTek, QHY and SVBONY therefore use both — hence "SDK + protocol wrapper" in the table above. gphoto is the only SDK-wrapper vendor whose "SDK" is open source: libgphoto2 is built from a vendored tarball (`AlpacaCore/external/libgphoto2/`, `scripts/build_bundled_gphoto.sh`) into a private prefix, and libraw is a system package — see `AlpacaCore/src/vendors/gphoto/CMakeLists.txt`.

#### Layer 3: Vendor implementation

**Location**: `src/vendors/<vendor>/<vendor>_<device>_driver.cpp`

- Concrete driver implementation
- Uses wrapper layer, never touches raw SDK directly
- Implements all pure virtual methods from Layer 1; the six ASCOM common members (`SupportedActions`, `Action`, `CanAction` and the three `Command*`) default to their not-implemented answer in `AlpacaDriver`, so a driver overrides them only to give them real behaviour (issue #1757)

See the [Development Guide](development.md) for step-by-step implementation.

### Vendor drivers

| Vendor | Device Types | Wrapper Type | Status |
|--------|-------------|--------------|--------|
| ZWO | Camera, Focuser (EAF), Rotator (CAA), FilterWheel (EFW), Switch (dew heater, ASIAIR power), Telescope (AM mount) | SDK + protocol wrapper | Production |
| QHY | Camera, FilterWheel (integrated CFW, e.g. miniCam8M; standalone QHYCFW3 over USB serial), Focuser (Q-Focuser, serial) | SDK + protocol wrapper | Production |
| Player One | Camera, FilterWheel (Phoenix Wheel), Switch (dew heater + fan) | SDK wrapper | Production |
| SVBONY | Camera, Switch (SV241 Pro power box, serial), Focuser (SV242, serial) | SDK + protocol wrapper | Production (SV242 untested on hardware) |
| Altair | Camera (ToupTek OEM: the ToupTek camera driver over libaltaircam, sharing `ToupcamFamilySDK` with ToupTek) | SDK wrapper | Production |
| ToupTek | Camera (incl. cooled + High Full Well), Focuser (AAF), FilterWheel (AFW-M), Switch (camera thermal: dew heater + fan; StellaVita power) | SDK + protocol wrapper | Production |
| iOptron | Telescope, Switch (iMate PowerBox), Focuser (iEAF / iAFS2/3; iFR focuser-rotator), Rotator (iFR, sharing one serial session with its focuser), FilterWheel (iEFW), Camera (iCAM, routed to the Player One SDK wrapper; iGuider guide camera, UVC over V4L2) | Protocol wrapper (+ Player One SDK wrapper for iCAM, V4L2 wrapper for iGuider) | Production |
| SynScan | Telescope | Protocol wrapper | Production |
| SkyWatcher (direct MC) | Telescope (Wave 100i/150i, AZ-GTi class, EQ-class boards e.g. EQM-35 Pro, motor controller protocol over USB or WiFi UDP) | Protocol wrapper | Production |
| Celestron | Telescope (NexStar hand controller; CGX/CGX-L direct USB AUX), Focuser (focus motor on its own USB port) | Protocol wrapper | Production (CGX-L direct USB untested) |
| OnStep | Telescope (generic DIY/retrofit mounts), Focuser (OnStepX focusers 1-6), Rotator (OnStepX), Switch (OnStepX auxiliary features), each sharing the controller's one link with the telescope | Protocol wrapper | Production |
| Losmandy Gemini | Focuser, CoverCalibrator (Astro Flat Panel Cover Lite, Astro Automatic FlatPanel v2, Motorized Flat Panel V3), Switch (Power & Data Hubs Advanced 3) | Protocol wrapper | Production |
| WandererAstro | CoverCalibrator (WandererCover V4), Rotator (WandererRotator Mini V1/V2, Lite V2), FilterWheel (SFW50/SFW50S/SFW36S), Switch (WandererBox Pro V3) | Protocol wrapper | Production |
| Alnitak | CoverCalibrator (flat panels and dust covers on the Alnitak serial commands: the DIY ArduinoFlatBox, Optec Flip-Flat and Flat-Man) | Protocol wrapper | In development (untested on hardware) |
| Astroasis | Focuser (Oasis Focuser) | Protocol wrapper | Production |
| Jackery | SafetyMonitor (battery charge threshold), Switch (read-only power station gauges), both sharing one Bluetooth LE session (Explorer 1000 v2) | Protocol wrapper (BlueZ over the system D-Bus) | Production |
| WeeWX | ObservingConditions | HTTP client | Production |
| Open-Meteo | ObservingConditions | HTTP client | Production |
| OpenWeather | ObservingConditions | HTTP client | Production |
| Allsky camera (`allsky`) | ObservingConditions (CloudCover from the star count in the camera's published image) | HTTP client, JPEG decoder (stb_image) | In development |
| Remote Alpaca (`remotealpaca`) | ObservingConditions, SafetyMonitor, Rotator, FilterWheel, Switch, Telescope, Focuser, CoverCalibrator, Dome and Camera of an upstream Alpaca server, served as proxied devices | Upstream Alpaca client over `util::HttpClient` | In development (fake evidence only) |
| Rainbow Astro | Telescope (RST/MC series, LX200-style protocol over USB serial or WiFi TCP) | Protocol wrapper | In development (RST-135E validated over USB; other models and WiFi on fake evidence only) |
| Bisque | Telescope | Script/protocol | In development |
| gphoto (DSLR/mirrorless) | Camera (Canon, Nikon, Sony via libgphoto2) | SDK wrapper (bundled libgphoto2 built from source, system libraw) | Production |

### Management components

- **Device Registry** — manages registered device instances and provides enumeration
- **Discovery Service** — handles Alpaca UDP discovery protocol

### Gold-standard driver behavior

Every driver should follow these runtime semantics:

- **Async connect/disconnect**: `connect()` and `disconnect()` return immediately and perform work in a background task
- **Connecting state**: `get_connecting()` reports true while connect/disconnect is in progress
- **Device state snapshot**: `get_device_state()` returns a populated list of Name/Value pairs representing key device telemetry
- **Connected property**: `set_connected()` stays synchronous to support legacy clients

Use the iOptron telescope driver as the reference implementation.

## AlpacaHTTP

AlpacaHTTP is the HTTP server layer. It translates Alpaca REST/JSON requests into AlpacaCore C++ method calls and serves the web management UI.

### Components

- **Server** (`src/http/server.cpp`) — POSIX socket server, thread-per-connection model, listens on port 6800
- **Router** (`src/http/router.cpp`) — maps HTTP routes to AlpacaCore driver method calls; the common `dispatch_device_method` stays there, and each device type's method dispatch is in its own `src/http/routes/<type>_routes.cpp` (issue #2081), sharing the router's helpers through `src/http/router_helpers.h`
- **Config** (`src/core/config.cpp`) — JSON-based device configuration, persisted to disk
- **Discovery** (`src/discovery/discovery.cpp`) — Alpaca UDP discovery responder (UDP port `discovery.port`, default 32227, configurable; applied on restart)
- **Web UI** (`web/`) — browser-based management interface for device configuration
- **Error Mapping** (`src/util/error_mapping.cpp`) — maps `AlpacaException` to Alpaca error numbers
- **JSON Utils** (`src/core/json_utils.cpp`) — request/response serialization

### Web management UI

The web UI is served as static files from the `web/` directory at `http://localhost:6800/`. On screen the
product is called **Ara Alpaca**; the package, the service, its paths and its API names are still `alpacabridge`.
It is one page with a menu, and each menu place has an address (`#devices`, `#add`, `#wifi`, `#updates`, `#logs`, `#box`):

- **Devices**: each device with its state, what to do about a problem, its settings, and what is plugged in but not set up yet
- **Add device**: type, brand and connection in steps (vendor-specific fields: connection type, port path, camera index, etc.); also the edit form
- **This box**: clock, WiFi and hotspot, software update, rig name and location, logs, advanced settings, restart and shut down

`web/format.js` holds the logic that needs no DOM (tested by `tests/web/`), `web/app.js` the wiring, `web/add_page.js` the
type and brand tiles and the plugged-in list (`GET /management/v1/attacheddevices`), `web/catalog_schema.js` the form's use of the
device catalog, `web/style.css` the colours (tokens for the default and the night theme) and the layout.

### WiFi manager and privileged operations

The WiFi section (3.4.0) is backed by `src/util/wifi_manager.cpp`, which drives
NetworkManager over the system D-Bus using sd-bus (libsystemd) in-process:
no subprocesses, no sudo. The API contract is documented in `wifi-api.md`;
routes live under `/management/v1/wifi/` in the router.

Privileged operations use two mechanisms, both scoped tightly:

- **Polkit**: the .deb ships
  `/usr/share/polkit-1/rules.d/50-alpacabridge-wifi.rules`, granting only the
  `alpacabridge` service user exactly five NetworkManager actions
  (`wifi.scan`, `settings.modify.system`, `network-control`,
  `enable-disable-wifi`, `wifi.share.protected`). `wifi.share.protected` is required for shared-mode (hotspot) activation.
  Requires the `polkitd` package on the image.
- **Ambient capabilities**: the systemd unit grants
  `CAP_SYS_TIME` (the synctime endpoint and a client's `Telescope.UTCDate`
  write on an NTP-less host, both `clock_settime`) and `CAP_NET_ADMIN`
  (wifi country endpoint, nl80211 `REQ_SET_REG` — the `iw reg set`
  equivalent). Ambient grants work despite `NoNewPrivileges=true` because
  systemd applies them at exec; `CapabilityBoundingSet` is limited to the
  same two.

**Software update** on the This box page (4.2.0, `src/util/software_update.cpp`,
[software-update.md](software-update.md)) adds a third mechanism for the one
thing neither of the above can do, run `apt` as root: the daemon asks systemd
over the same sd-bus connection to start the root-owned oneshot unit
`alpacabridge-update.service`, whose `ExecStart` is fixed to the packaged
helper script, and a second polkit rule
(`50-alpacabridge-update.rules`) lets the service user start exactly that unit
and the two update-channel instances (`alpacabridge-channel@stable.service`, `@beta.service`, which add or remove the beta apt source) and nothing else. The version check needs no privilege at all: it fetches the
repository's `Packages` index with libcurl in-process. The unit is not started while a connected
camera exposes or a connected mount slews, pulse-guides or tracks (`src/http/rig_busy.h`). Routes live under
`/management/v1/update/`. The suite install (`src/util/suite_install.cpp`,
[suite-install.md](suite-install.md)) uses the same mechanism with one more
unit, `alpacabridge-suite.service`: for the Ara app, under `/management/v1/suite/`,
it installs the Ara packages that the board does not have and updates all three
parts together. When an update fails or loses its power, the old versions and
settings come back where possible. Besides the rig check above the daemon asks Ara Server on
`127.0.0.1:5555` whether it is busy.

Every state-changing management request carries a CSRF guard (browser
`Origin` header must match `Host`, else 403); the surface is otherwise
unauthenticated per the trusted-LAN model, and the guard is what keeps that
stance from extending to pages the operator merely has open in a browser on
the same LAN. `GET` is exempt everywhere, so the web portal's polling is
unaffected, and non-browser clients send no `Origin` at all. The guard
reached the WiFi endpoints first (PR #198), then `synctime` and the
`Telescope.UTCDate` setter (issues #298 and #401 respectively), and as of
issue #348 the rest:
`restart`, `shutdown`, `configuredevice`, `updatedevice`, `removedevice`, `loglevel`, the
`description` `PUT`/`POST` and both forms of `DELETE /management/v1/logfiles` (the
collection and a single named file), and since 4.2.0 `update/check` and
`update/install` (and `update/channel`). Note that
it compares the request's `Origin` against the request's own `Host`, so it
stops a drive-by from an attacker-controlled origin but not DNS rebinding
(issue #392). `GET /management/v1/buildinfo` (3.6.0) is a read-only companion
to `description`, kept separate because the `description` payload is fixed by
the ASCOM spec: it serves the git branch, short commit, dirty flag,
release-tag state and normalized `origin` URL captured at CMake configure
time, which is what lets the web UI badge a build that did not come from a
release tag. Being part of the same unauthenticated surface, it publishes the
checkout's branch name and remote URL to anyone on the LAN. The persisted wifi
country lives in `/var/lib/alpacabridge/config/wifi_country` and is
re-applied at daemon startup in `main()` before NetworkManager's boot-time
hotspot autoconnect.

## Workspace structure

```
AlpacaBridge/
+- AlpacaCore/                        # Driver library
|   +- include/alpacacore/            # Public headers
|   |   +- *_driver.h                 # Device driver interfaces
|   |   +- vendor/                    # Vendor wrapper headers
|   |       +- zwo/ qhy/ ioptron/ ... # One directory per vendor
|   +- src/
|   |   +- core/                      # Base implementations, utilities
|   |   +- vendors/                   # Vendor-specific implementations
|   |   |   +- zwo/ qhy/ ioptron/    # One directory per vendor
|   |   |   +- synscan/ celestron/
|   |   |   +- playerone/ svbony/ touptek/ altair/
|   |   |   +- gemini/ wandererastro/ weewx/ openweather/ openmeteo/ allsky/ bisque/
|   |   |   +- gphoto/                # libgphoto2 tarball is under external/libgphoto2; libraw is a system package
|   |   +- management/               # Device registry
|   +- external/                      # Vendor SDKs and protocol docs
|   |   +- ZWO/ QHY/ PlayerOne/      # SDK libraries
|   |   +- SVBONY/ ToupTek/ Altair/
|   |   +- iOptron/ SynScan/         # Protocol documentation
|   |   +- Celestron/ Losmandy/
|   |   +- WandererAstro/            # WandererCover V4 serial protocol docs
|   |   +- Alnitak/                  # Alnitak generic commands notes
|   |   +- Gemini/                   # Power & Data Hubs Advanced 3 protocol notes
|   |   +- Bisque/                   # In development
|   +- tests/                        # Catch2 unit tests
|   +- conformu/                     # ConformU validation reports
|       +- ZWO/ QHY/ iOptron/ ...    # Per-vendor, per-model results
|
+- AlpacaHTTP/                        # HTTP server
|   +- include/alpacahttp/           # Public headers
|   +- src/
|   |   +- core/                     # Config, request/response, JSON
|   |   +- http/                     # Server, router
|   |   |   +- routes/               # Per-device-type method dispatch
|   |   +- discovery/                # Alpaca UDP discovery
|   |   +- util/                     # Logging, error mapping
|   +- web/                          # Management UI (HTML/JS/CSS)
|   +- tests/                        # HTTP routing/config tests
|
+- debian/                            # Debian packaging
+- docs/                              # Documentation
+- AGENTS.md                          # AI driver development guide
+- CONTEXT.md                         # Domain glossary
+- SUPPORTED-DRIVERS.md               # ConformU-validated driver matrix
+- CHANGELOG.md                       # Release notes
+- build_and_run.sh                   # Build and start server
+- run_all_tests.sh                   # Run all test suites
+- install_alpaca_service.sh          # Install as systemd service
```

## Modules

The HTTP → contract → vendor driver → SDK boundary above is being deepened into
named modules, one PR-sized slice at a time ([design review #584](https://github.com/open-astro/AlpacaBridge/issues/584)).
Use these names in issues, PRs and records. Domain terms are defined in
[CONTEXT.md](../CONTEXT.md).

| Module | What it owns | State |
|--------|--------------|-------|
| Fake ConformU row reach | Selects the fake device tests for each pull request from the workflow paths and run list | [conformu_fake_reach.py](../scripts/conformu_fake_reach.py) checks the paths and vendor mappings in CI and local pre-flight (#4176) |
| Device Catalog | One descriptor per (vendor, device) declaring its config fields, roles and construction; AlpacaHTTP bridges JSON once and serves the schema | In place: every vendor has a descriptor and the router includes no vendor header (layering gate at zero); [decision 0004](decisions/0004-device-catalog.md) |
| HTTP route bundles | The router's per-device-type routes, one bundle per Alpaca device type; the common `dispatch_device_method` stays in the router | Done: each of the ten types' dispatch is in `src/http/routes/<type>_routes.cpp`; the helpers they share with the router are declared once in `src/http/router_helpers.h` ([#2081](https://github.com/open-astro/AlpacaBridge/issues/2081)) |
| Task clock | Every driver wait and deadline, through one injectable clock with a fake for tests | Utility landed (#697); the drivers on it are the Adoption table of [decision 0005](decisions/0005-task-clock.md) |
| Async operation slot | One cancellable, generation-tagged background body per slot, telling cancelled from superseded; piloted on the SkyWatcher telescope | Utility landed (#717); on `main` only (not `stable/5.0`); the drivers on it are the Adoption table of [decision 0006](decisions/0006-async-operation-ownership.md) |
| State snapshot | Device state measured once and served to getters and DeviceState without a device transaction | Utility landed (#998); the drivers served from it are the Adoption table of [decision 0010](decisions/0010-snapshot-served-state.md) |
| Polled state | One value a poll-fed driver owns: the poll cadence, the fault latch, stale-to-lost and the frame served to getters, composed from the state snapshot, the link-health latch and an async operation slot | Utility landed (#1597); Astroasis and QHY focusers on it, the rest are `PolledState` rows in the Adoption table of [decision 0010](decisions/0010-snapshot-served-state.md) as they move |
| Lost-link latch | An SDK driver's lost link as one value: the link epoch word, the loss reason and the loss stamp, latched once per outage and cleared by Connect or Disconnect in the same step (`util::LostLinkLatch`, `util/link_epoch.h`); the driver keeps its loss evidence, reason text, log line and after-loss action | Module landed ([#3308](https://github.com/open-astro/AlpacaBridge/issues/3308)); the ZWO focuser, rotator and filter wheel and the Player One camera on it; the ZWO camera and dew heater switch, the SVBONY camera and the QHY integrated wheel are next |
| Stale-fault loss | Decision 0009 rule 2(b) for a driver with no poll: a status fault that stood for the staleness bound becomes a lost link, with one reason wording, the fault text sanitised, and one latch, log and close order (`util::stale_fault_reason`, `util::latch_lost_link`, `util::lose_link_if_fault_stale`, `util/stale_fault_loss.h`); the driver keeps its unit label and its close step | Module landed ([#3776](https://github.com/open-astro/AlpacaBridge/issues/3776)); the eight `LostLinkLatch` drivers latch through it, and the ZWO dew heater, the iOptron iEFW and iFR, the PrimaLuceLab units and the Gemini PDH take its reason wording |
| MoveAxis cap | A telescope's per-axis MoveAxis time limit: two slots, the start guard, the deadline run, the outcome handed to the driver as a value and the fail-closed stop of a refused start (`util::MoveAxisCap`, `util/move_axis_cap.h`); the driver keeps its stop hooks, ownership check and state | Module landed ([#3304](https://github.com/open-astro/AlpacaBridge/issues/3304)); every native mount driver on it (Bisque, OnStep, NexStar, iOptron, SynScan, Sky-Watcher, ZWO, Rainbow Astro); an optional early stop serves the iOptron altitude floor |
| Test-seam fields | A driver's test hooks and thread-factory seams as named fields of one struct, reached through one access function per driver (`util::TestHook`, `util::TestSpawn`, `util/test_seams.h`); poll control and state queries stay free functions | Landed ([#3887](https://github.com/open-astro/AlpacaBridge/issues/3887)); every driver with callback hooks or thread-factory seams is on it ([#3888](https://github.com/open-astro/AlpacaBridge/issues/3888)) |
| SDK seams | An abstract SDK interface per vendor library with real, fake and locked adapters, so driver paths test without hardware | The seams in place are the Adoption table of [decision 0015](decisions/0015-sdk-seams.md); rules in [the testing instructions](../.github/instructions/testing.instructions.md#hardware-free-driver-tests-via-the-sdk-seam-touptek-qhy-gphoto-and-svbony-camera--extend-to-other-vendors) |

## Threading model

- **No global mutable state** — all state is instance-local
- **Device instances manage their own locking** — each driver instance is responsible for thread safety
- **AlpacaHTTP uses thread-per-connection** — each accepted socket spawns a worker thread
- **Higher layers manage concurrency** — AlpacaCore provides thread-safe primitives, but concurrency is managed by AlpacaHTTP

## Error handling

- **Single exception type**: `AlpacaException` (derived from `std::runtime_error`)
- **No error-code return values** — use exceptions for error handling
- **AlpacaHTTP maps exceptions** to Alpaca error numbers in HTTP responses

## Units and conventions

| Quantity | Unit |
|----------|------|
| Exposure | seconds |
| Angles | degrees |
| RA | hours |
| Dec | degrees |
| Pixel size | microns |
| Time | UTC, `std::chrono` |
| Wavelengths | nm |

## Platform support

- **Debian 13 (Trixie)** on arm64 — the only supported architecture
- arm64 targets: Raspberry Pi 3B+/4/5, Rockchip SBCs, OrangePi, iOptron iMate
- 64-bit only — no 32-bit, no amd64/x86_64
- Build scripts and CMake hard-fail on non-arm64 hosts

## Further reading

- [Development Guide](development.md) — building, testing, writing drivers, Claude Code skills
- [Troubleshooting](troubleshooting.md) — common build and runtime issues
- [ASCOM Alpaca API Specification](https://ascom-standards.org/api/)
