# Finding the instructions for a task

Read `AGENTS.md` in full for every task. It owns the core rules: architecture,
guardrails and the rules every change follows. Then read the applicable shared
topic files and vendor files below in full, following relevant links. A shared-file change can affect a vendor even when its filename
does not match a vendor glob: select by task and affected behavior as well as path.
Domain terms used across these files are defined in [CONTEXT.md](../CONTEXT.md).
For a cross-vendor audit, read all vendor files. Revisit this index as scope grows.

The `applyTo` fields support GitHub clients. Claude Code uses the matching `paths`
fields in `.claude/rules/`: those small adapters require reading the same canonical
files below, and `CLAUDE.md` imports the core and this index. Other agents follow
this index from `AGENTS.md`; the component Cursor rules also point here. Automatic
attachment is a convenience, not a substitute for completing the required reads.
If a client truncates instructions or tool output, continue reading in chunks.
When starting from a component directory, all paths below still name files in the
repository root.

## Shared topics

These hold the cross-vendor rules. Read every one the task touches.

| Task or affected area | Read |
| --- | --- |
| Any driver, wrapper, thread, connect/disconnect path, firmware cache, link health | [Driver lifecycle](../.github/instructions/driver-lifecycle.instructions.md) |
| Error codes, DeviceState, telescope, camera ROI, filter wheel, thermal and GPIO switch semantics | [ASCOM contract](../.github/instructions/ascom-contract.instructions.md) |
| Serial or socket I/O, port scans, auto-detect factories | [Serial and auto-detect](../.github/instructions/serial-autodetect.instructions.md) |
| Unit tests, fakes, SDK seams, required driver cases, ConformU version | [Testing](../.github/instructions/testing.instructions.md) |
| CI jobs, `scripts/`, pre-flight, stress harness, review bot | [CI gates](../.github/instructions/ci-gates.instructions.md) |
| CMake vendor wiring, SDK `.so`, `.deb`, versions, changelog fragments, releases, root helpers | [Packaging and release](../.github/instructions/packaging-release.instructions.md) |
| New vendor or device type in AlpacaHTTP, web UI forms, logging and log endpoints | [HTTP integration](../.github/instructions/http-integration.instructions.md) |

## Scoped guidance

| Task or affected hardware | Read |
| --- | --- |
| ZWO, ASI cameras, EAF, EFW, CAA, AM mounts, ASIAIR power ports | [ZWO](../.github/instructions/zwo.instructions.md) |
| QHY cameras, integrated CFW, or the Q-Focuser | [QHY](../.github/instructions/qhy.instructions.md) |
| SVBONY cameras | [SVBONY](../.github/instructions/svbony.instructions.md) |
| ToupTek cameras, AFW, AAF, StellaVita, or SC715C rebadge | [ToupTek](../.github/instructions/touptek.instructions.md) |
| Altair Astro cameras (ToupTek OEM, libaltaircam) | [Altair](../.github/instructions/altair.instructions.md) |
| Player One cameras, Phoenix wheels, thermal switch, iCAM camera backend | [Player One](../.github/instructions/playerone.instructions.md) |
| SynScan handset path | [SynScan](../.github/instructions/synscan.instructions.md) |
| SkyWatcher direct motor controller, Wave, EQ-class Synta | [SkyWatcher](../.github/instructions/skywatcher.instructions.md) |
| iOptron mounts, iEAF/iAFS, iEFW, iFR focuser-rotator, iMate, or iCAM configuration | [iOptron](../.github/instructions/ioptron.instructions.md) |
| Celestron NexStar | [Celestron](../.github/instructions/celestron.instructions.md) |
| Bisque, Paramount, TheSkyX | [Bisque](../.github/instructions/bisque.instructions.md) |
| Astroasis Oasis | [Astroasis](../.github/instructions/astroasis.instructions.md) |
| Alnitak protocol flat panels and dust covers (ArduinoFlatBox, Optec Flip-Flat, Flat-Man) | [Alnitak](../.github/instructions/alnitak.instructions.md) |
| Deep Sky Dad FP1/FP2 flat panels | [Deep Sky Dad](../.github/instructions/deepskydad.instructions.md) |
| Pegasus Astro Falcon Rotator v2 | [Pegasus Astro](../.github/instructions/pegasusastro.instructions.md) |
| PrimaLuceLab ESATTO, SESTO SENSO 3 focusers, the ARCO rotator, the ALTO cover motor and the GIOTTO flat panel | [PrimaLuceLab](../.github/instructions/primalucelab.instructions.md) |
| Gemini focuser, covers, flat panels, PDH | [Gemini](../.github/instructions/gemini.instructions.md) |
| Jackery Explorer power stations over Bluetooth LE (BlueZ) | [Jackery](../.github/instructions/jackery.instructions.md) |
| WandererAstro covers, rotators, SFW wheels, boxes | [WandererAstro](../.github/instructions/wandererastro.instructions.md) |
| WeeWX weather integration | [WeeWX](../.github/instructions/weewx.instructions.md) |
| Open-Meteo weather service | [Open-Meteo](../.github/instructions/openmeteo.instructions.md) |
| OpenWeather weather service | [OpenWeather](../.github/instructions/openweather.instructions.md) |
| Allsky camera cloud cover (star count in the published allsky image) | [Allsky](../.github/instructions/allsky.instructions.md) |
| Conditions safety monitor (rules over the bridge's ObservingConditions devices) | [Conditions](../.github/instructions/conditions.instructions.md) |
| remotealpaca upstream Alpaca client and proxied devices (OmniSim) | [remotealpaca](../.github/instructions/remotealpaca.instructions.md) |
| OnStep mounts, focusers, rotators and auxiliary switches | [OnStep](../.github/instructions/onstep.instructions.md) |
| Rainbow Astro RST/MC mounts (HUBO-i controller) | [Rainbow Astro](../.github/instructions/rainbowastro.instructions.md) |
| GPhoto DSLR and mirrorless cameras (Canon, Nikon, Sony via libgphoto2) | [GPhoto](../.github/instructions/gphoto.instructions.md) |
| Any AlpacaHTTP change, routing, serialization, API or HTTP tests | [AlpacaHTTP conformance](../.github/instructions/alpaca-http-conformance.instructions.md) |
| WiFi management, startup, routing, web UI, polkit or network setup | [WiFi manager](../.github/instructions/wifi-manager.instructions.md) |

Vendor instructions apply to implementation, wrapper headers, SDK integration,
corresponding tests and reports. Shared HTTP routing/configuration changes also
require the affected vendor instructions. For an SC715C task, read SVBONY and
ToupTek; for an Altair task, read Altair and ToupTek; for an iCAM task, read
iOptron and Player One. A vendor comparison requires the files for all vendors
being compared. The scoped files contain vendor-specific
deltas only; a rule affecting a second vendor belongs in the matching shared topic file.

## Issue tracker

AGENTS.md points at `docs/agents/issue-tracker.md` for `gh` CLI conventions
when working with GitHub Issues. Read it before creating, listing, or
commenting on an issue.

## Failure and decision memory

- [Failure index](failures/README.md): incidents, root causes, prevention and concrete evidence.
- [Decision index](decisions/README.md): current choices, rejected alternatives and consequences.

Read the relevant records before changing the behavior they explain. Historical
snapshots are evidence, not overrides of current rules or current implementation.
When documenting new lessons, link each record directly from its owning vendor
instruction file or shared topic file, as well as the memory index.
Update the applicable owner and index rather than
copying rules into multiple places. See [instruction validation](instruction-validation.md)
for the automated checks and their limits.
