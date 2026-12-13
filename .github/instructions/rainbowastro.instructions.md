---
applyTo: "AlpacaCore/src/vendors/rainbowastro/**,AlpacaCore/include/alpacacore/vendor/rainbowastro/**,AlpacaCore/tests/*rainbowastro*,AlpacaCore/conformu/RainbowAstro/**,AlpacaCore/external/RainbowAstro/**"
---

### Rainbow Astro

Devices: Telescope. Rainbow Astro RST-135, RST-135E, RST-150H, RST-300, RST-400, RST-1500, RST-2000F and MC700GEII
(the "RST series": home sensor, `CanFindHome` true) and MC200GE, MC300GE, MC500GE, MC700GE and MC1300GE
(`CanFindHome` false), all on the HUBO-i controller and all German polar.

No vendor SDK. The protocol reference is our own clean-room summary,
[`AlpacaCore/external/RainbowAstro/RST-protocol.md`](../../AlpacaCore/external/RainbowAstro/RST-protocol.md), written
from the behaviour of the vendor's HUBO-i ASCOM driver V2.1.2 and the vendor protocol PDFs (revisions 191217 and
200629), with INDI and INDIGO only as a cross-check. Every statement there carries an evidence tag; only `[H]` was
seen on a real mount (RST-135, firmware 220406). Its section 9 is the list of open hardware questions, and the code
marks each place that depends on one with `TODO(rainbowastro-hw):`. Read the protocol summary before a driver or
fake change relies on a reply format.

**Evidence status: fake evidence only.** No Rainbow mount has run this driver. There is no ConformU report and no
`SUPPORTED-DRIVERS.md` or README row until a bare-mount run commits one. ConformU telescope runs are bare mount only
(`AGENTS.md`, SAFETY). Before a ConformU run set the handset's tracking rate to sidereal: a mount left on the user
rate (`CT3`) makes `TrackingRate` refuse (see below), and ConformU reads it first.

#### Transport and identity

- USB serial through the mount's FTDI adapter at a fixed 115200 8N1 (no baud field), or TCP to the mount's WiFi
  access point, default `192.168.5.1:7100` (configurable host and port). The handset makes USB and WiFi exclusive
  (Menu, Communication), and the access point serves one client, so every network link takes an exclusive
  `util::NetworkEndpointClaim` (shared with ZWO): two entries of this server never open one address.
- Framing: every reply is `:XX...#`. Unsolicited `:MMx#` (GoTo end), `:CHx#` (home end) and `:CM...#` frames can
  arrive in the middle of any exchange, so the wrapper has no reader thread and never flushes input: the caller that
  holds the I/O lock reads until its own reply and routes other frames by their two-letter prefix (events to a
  mailbox the driver drains, set echoes such as `:CTA#` dropped). A `:` inside an open frame is payload
  (`:GR21:12:12.7#`) unless a known reply prefix follows it. `:CT#` is overloaded (tracking rate `CT0`-`CT3`,
  temperature with a `|`, set echo with a letter): classified by shape and by the outstanding request, never by the
  first digit. `:Sr` and `:Sd` may answer a bare `1` outside any frame, possibly glued to the next frame; a missing
  `1` fails the slew before `:MS#` goes out. `TODO(rainbowastro-hw):` whether the `1` is sent over WiFi and on every
  firmware (protocol section 9 item 7).
- Identity: `:AV#` first; a six-digit `:AVyymmdd#` proves the device. Only on an explicit Serial or Network endpoint,
  and only when `:AV#` was silent, the driver sends `:AU#` (serial) or `:AW#` (network) and `:AR#` (select the
  interface and the Rainbow protocol), then `:AV#` up to three times. It never sends `:SPH#` or `:SPE#`. The refusal
  tells the operator to set the handset to the Rainbow protocol and use the interface the handset has active.
- Firmware gate: below 200625 Connect fails with "Rainbow Astro mount firmware 200625 or newer is required (mount
  reports <yymmdd>); update the mount firmware". There is no degraded mode, so the driver assumes the per-axis stops
  (`:Qn#`, `:Qs#`, `:Qe#`, `:Qw#`), the speed preset reads (`:CU0#`-`:CU3#`), the clock commands and `:CL#`.
  `TODO(rainbowastro-hw):` the real minimum per model (protocol section 9 item 3).
- Auto-Detect: `scan_rainbowastro_mounts()` runs the shared `util::scan_serial_ports`
  ([decision 0029](../../docs/decisions/0029-shared-auto-detect-scan.md)) over FTDI ports only
  (`rainbowastro_usb_tokens()`: `FTDI`, `0403`): by-id links whose name carries a token first, then raw ttyUSB and
  ttyACM nodes in numeric order whose sysfs descriptor matches, each canonical path once. An FTDI chip whose by-id name
  carries no token is found through its raw node. Each candidate first gets the SynScan hand controller echo check at
  9600 (`util::exchange_synscan_echo_on_fd`, the Sky-Watcher scan's guard), and a port that answers it is skipped; the
  others get one read-only `:AV#` at 115200, all probes at once. A port a connected Rainbow Astro entry holds is
  counted unprobed, so every mount keeps its index; `resolve_rainbowastro_auto()` picks the index and refuses one past
  the mounts found with "Rainbow Astro mount index N out of range (detected M)" (no mount at all at an index other
  than 0 is `util::serial_auto_detect_failed_message`). A port the link claim refuses (a sibling's placeholder) is
  never kept as the resolved endpoint, so the next connect scans again. Every line of this vendor is under
  `RainbowAstro`: the shared scan logs its "Probing", "Found" and "Counted" lines under it (`SerialScanSpec::log_tag`),
  and the scan adds one DEBUG line with the firmware of each mount it found. Tests redirect the scan only through
  `catalog::AttachedDeviceRoots`. With no serial mount found, mount index 0 falls back to the access point address,
  unprobed (a probe would take its only client slot); the connect then runs the identity check.
  Everything is resolved at connect, never in the factory. A user with another mount's FTDI cable plugged in should
  choose USB Serial with an explicit port.

#### Served state

Getters read a `util::PolledState` frame ([decision 0010](../../docs/decisions/0010-snapshot-served-state.md)), polled
every second: `:GR# :GD# :CL# :AT#` each tick (a missing `GR`/`GD` fails the poll), `:GA# :GZ#` every second tick,
`:CY# :Ct?#` (and `:GH#` on the RST series) every fifth. `:GY#`, `:CP#`, `:Cv#` and `:CT#` are diagnostics: logged
on change, never published (DeviceState has the base member set only). What stale means per getter:

- `RightAscension`, `Declination`, `Altitude`, `Azimuth`, `Tracking`: the last reading; a frame older than 3 s
  refuses with the fault text once three polls failed, and the link is lost after `util::kLinkStalenessBound`
  ([decision 0009](../../docs/decisions/0009-link-loss-and-relink-policy.md)).
- `Slewing`: true while a slew hold, a motion body, a jog or `CL1` says so; it never ends on the hold alone, only on a
  device reading (`MM0`, `CL0` read after the dispatch, or a still position at the target).
- `SideOfPier`: mechanical, from the Dec axis angle `:CY#` minus the `:CG3#` offset (over 90 is `pierWest`);
  `pierUnknown` when either was never answered. Re-read at every landing. `TODO(rainbowastro-hw):` `:CY#`/`:CG3#`
  were seen on the RST-135 only (protocol section 9 item 16).
- `TrackingRate`: `CT0` sidereal, `CT2` lunar, `CT1` solar (not the DriveRates order). `CT3`, the handset's user
  rate, has no DriveRates value: the getter refuses `InvalidOperation` saying so, and the driver never selects
  `:CtU#`. No rate offsets (`CanSetRightAscensionRate`/`CanSetDeclinationRate` false).

#### Motion

- GoTo while a GoTo, Park or FindHome runs: refused `InvalidOperation`. Completion comes from `MM` events and the
  `:CL#` poll, attributed by wire sequence so an event read before a dispatch never lands it. A `:Q#` the driver sends
  during its own GoTo expects one `MME` and consumes it. `TODO(rainbowastro-hw):` the `MML`/`MMU`/`MME` codes and
  whether a refused GoTo answers at once (protocol section 9 item 8).
- MoveAxis: one continuous `AxisRates` range per axis, 0.1x sidereal to the `:CU3#` max preset. A rate that is not
  exactly a preset is written into the matching preset slot (`:Cu0=D.D#` up to 1x, else `:Cu1=`-`:Cu3=` as an integer
  multiple of sidereal, nearest representable value, logged at INFO) and selected; the value read at connect is
  written back when that axis's motion ends (stop, abort, supersede, failure, Disconnect with the link up), and the
  next Connect restores a value a lost link left behind before it reads the presets. The speed select (`:RG#`,
  `:RC#`, `:RM#`, `:RS#`) is global: a jog or pulse that needs another speed than the one the other axis is using is
  refused `InvalidOperation` before anything is sent; the same speed is shared. `TODO(rainbowastro-hw):` whether
  `:Cu1=`-`:Cu3=` persist in flash (protocol section 9 item 19).
- Guide rate: one value for both axes (`:Cu0=`, 0.1x to 1.0x sidereal); a write to either axis sets both, and a write
  is refused while a pulse or a slow jog uses that slot. The presets count in the vendor's 15"/s, but the argument
  bound's 1.0x is ASCOM's 15.0411"/s (the Celestron and SynScan constant), so a client's 1.0x is accepted and goes out
  as `:Cu0=1.0#`. PulseGuide is host-timed on its axis and ends with that axis's own stop, tried three times; a
  turn-off that never goes out is kept on `IsPulseGuiding` (the axis may still move) until the next command on that
  axis or a reconnect. A pulse first puts back a `CU0` a MoveAxis left written (an AbortSlew whose stop check did
  not verify), and refuses if it cannot. `TODO(rainbowastro-hw):` the 15 ms minimum pulse from the user manual
  (1-14 ms are sent).
- North/South: `:Ms#` moves Dec+ (north) and `:Mn#` Dec- (south), per the vendor driver and protocol PDF (INDI swaps
  them). `TODO(rainbowastro-hw):` check the physical sense on a bare mount on both pier sides (protocol section 9
  item 11).
- AbortSlew sends `:Q#` before any check that can fail, verifies the stop and restores tracking from `:AT#`; on an
  idle mount (no stop check) and for a MoveAxis stop of an idle axis, `:AT#` is read and `:CtA#` sent when the stop
  dropped Tracking. A kept motion failure (a GOTO, Park or FindHome error, a MoveAxis cap, an unverified stop) is
  raised by `Slewing` until the next motion command of any kind, or a reconnect.
  `TODO(rainbowastro-hw):` whether `:Q#` stops tracking and whether the per-axis stops stop only their axis (protocol
  section 9 item 10).
- Park is host-side: the mount has no park command or park state. Park runs an Alt/Az GoTo (`:Sa`, `:Sz`, `:MA#`) to
  the configured `parkAltitude`/`parkAzimuth` (default Alt 0, Az 270, the vendor's EQ north Park1), then `:CtL#`.
  `AtPark` is in memory and reads false after a server restart, as for Celestron and SynScan. SetPark stores the
  current Alt/Az for this server run only. `Tracking=true` while parked is refused `InvalidWhileParked`, because
  `:CtA#` unparks the mount on the wire. A relink with a park in flight stops it.
- FindHome (RST series): `:Ch#`, ended by `CHO` (found) or `CH0`/`CH<` (RA or Dec search failed, kept as the error),
  bounded by `util::kMaxHomeSearchDuration`, never retried. `TODO(rainbowastro-hw):` `:AH#`/`:GH#` behaviour and
  `:Ch#` on the MC models (protocol section 9 item 12).
- Sync (`:Ck`) has no reply: it is confirmed by reading the position back, and `:CG3#` is re-read after it.
  `CanSetPierSide` is false; `DestinationSideOfPier` answers `MethodNotImplemented` after argument validation (the
  mount flips by its own rule). `:Af#` (the vendor's forced-flip flag) is never sent.

#### Site and clock

There are no site fields: the driver reads the site from the mount (`:Gt#`, `:Gg#`; longitude is West-positive on
the wire). The UTC offset is seeded from the mount's clock (`:GC#`, `:GL#`, `:GG#`; `:GG#`'s sign is inverted against
the handset) ([decision 0014](../../docs/decisions/0014-utc-offset.md)). `:GC#` is read before and after `:GL#`, and
`:GL#` again when the two dates differ, so a read across the mount's local midnight never pairs the old date with the
new day's time. Host time is written (`:SG`, `:SC`, `:SL`)
only while the shared host-clock trust allows it. `TODO(rainbowastro-hw):` whether pointing uses the mount clock and
the inverted `:SG` sign (protocol section 9 item 22).

#### Configuration

Fields are in `AlpacaCore/src/vendors/rainbowastro/rainbowastro_fields.h`: `connectionType` (auto, serial, network),
`portPath`, `host`, `tcpPort`, `mountIndex` (not on the form), `model` (exact names, never a prefix match: the
vendor driver reselects `MC700GE` as `MC700GEII`), `parkAltitude`, `parkAzimuth`, the optics and the shared motion
limits. The raw `CommandBlind`/`CommandBool`/`CommandString` members are not forwarded in v1 (the base class
refuses them), so there is no raw-motion switch.
