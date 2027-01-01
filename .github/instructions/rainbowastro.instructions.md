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

**Evidence status: one committed hardware report.** A bare RST-135E (firmware 260319, USB to the server, ConformU
4.5.3 from a macOS client over the network) passed ConformU on 2026-12-21 with 0 errors, 0 issues, 0 configuration
alerts and every member inside its target time:
[`AlpacaCore/conformu/RainbowAstro/RST-135E/Linux-arm64.txt`](../../AlpacaCore/conformu/RainbowAstro/RST-135E/Linux-arm64.txt).
Two earlier runs that day settled the pier-side Dec sense and the DestinationSideOfPier rule. WiFi, the other RST
models and the MC models are unvalidated: everything not in that report is fake evidence only. A report run needs:

- **Pulse guide movement tolerance 2** (ConformU Settings, Telescope tab; default 1). `:GR#` resolves 0.1 s of RA,
  and ConformU's RA tolerance at 1 arcsec is 0.067 s, so a one-step flicker fails a check whose motion was right
  (protocol section 5). At 2 arcsec the RA tolerance is 0.134 s, more than one step; Dec is held to 2 arcsec. Every
  value in the report is still the mount's reading, and each pulse-guide line prints the tolerance. This is not a
  tolerance loosened for noise: it applies to this readout step only.
- **Every extended telescope test on**, the SideOfPier write test included: any omitted group is a configuration
  alert, which keeps ConformU from printing its pass line. With `CanSetPierSide` false the write test is one
  refused write, and nothing moves.
- **A start above the horizon.** The home and default park position is Alt 0, Az 270 (counterweight down, saddle
  turned 90 degrees: the equator, six hours west), where the mount can read `-00*00'01.0` and ConformU's Altitude
  check fails on any negative value. Home, then move the mount 20 to 30 degrees up before the run.
- The handset's tracking rate on sidereal: a mount left on the user rate (`CT3`) makes `TrackingRate` refuse (see
  below), and ConformU reads it first. The server log at TRACE. A bare mount (`AGENTS.md`, SAFETY).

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
`:CY# :Ct?#` (and `:GH#` on the RST series, and `:CG3#` while it is unknown) every fifth. `:GY#`, `:CP#`, `:Cv#` and
`:CT#` are diagnostics: logged on change, never published (DeviceState has the base member set only). A client
exchange waits for at most the one poll exchange on the wire: the poll yields the I/O lock between exchanges while a
client waits (the #2165 shape). Each exchange is logged at TRACE (`CMD :GR# RESP :GR...# in N ms`,
`CMD :CtL# (blind)`, `CMD :Sr... ack in N ms`). ConformU runs from a macOS client marked its second
`Tracking Write` at 0.10 to 0.13 s (FAST) in nearly every run. That line times the first `TrackingRates` read
(ConformU 4.5.3 labels it wrongly), and in the runs of 2026-12-22 that request reached the server about 110 ms after
ConformU started its timer and was answered within a few ms. `CanMoveAxis`, `Connected` and `Description` were marked
once each. The time is outside the driver (protocol section 9 item 37). The committed report run had none. What
stale means per getter:

- `RightAscension`, `Declination`, `Altitude`, `Azimuth`, `Tracking`: the last reading; a frame older than 3 s
  refuses with the fault text once three polls failed, and the link is lost after `util::kLinkStalenessBound`
  ([decision 0009](../../docs/decisions/0009-link-loss-and-relink-policy.md)).
- `Slewing`: true while a slew hold, a motion body, a jog or `CL1` says so, and for the settle time after a GoTo landed;
  a slew never ends on the hold alone, only on a device reading (`MM0`, `CL0` read after the dispatch, or a still
  position at the target).
- `SideOfPier`: mechanical, from the Dec axis angle `:CY#` minus the `:CG3#` offset (over 90 is `pierWest`).
  `:CY#` is re-read at every landing and verified stop check; when that re-read fails the stale angle is dropped, not
  served, until the next slow tick reads it. A `:CG3#` the connect missed is asked again in the slow poll tier (every
  fifth poll, every 60th after three misses) until it answers. A Sync drops both before it sends `:Ck` (`:CG3#`
  moves with a Sync), so a Sync that fails at any later step keeps neither (#4018). While either is missing the side is the one last read (`pier_side_latch_`,
  under `mutex_`, no I/O). When none was read this session it is predicted from the hour angle (`past_pole_locked()`:
  the DestinationSideOfPier rule on the served RA, the mount clock and the site), once, when the fallback first
  applies, with one WARN per connection (a reconnect logs it again); `pierUnknown` only when the site or the mount
  clock is missing too. Without a reading the side is predicted again only when a GOTO, Park or FindHome ends
  (`repredict_pier_side_locked()`): landed (a flip the mount chose included), or failed or stopped after the mount was
  seen moving (`GotoWatch::moved`), from the RA held then (Park, an Alt/Az GOTO and a failure: the RA the poll last
  read). A MoveAxis on axis 1 that passes a pole turns it over (#3986, below). The RST tracks past the meridian up to
  its handset limit and keeps its side, so a prediction made on every read would flip SideOfPier and the Dec guide sense at hour angle 0 with no axis move. A Sync moves no axis, and
  an RA MoveAxis and PulseGuide keep the side too. A slew the driver did not command (the handset's) can leave the side
  wrong until the next driver slew or axis reading. A `:CY#`/`:CG3#` reading always wins.
  A Dec jog is followed on the position readings (`follow_dec_jog_locked()`): past either pole the RA reads 12 h away,
  so a jump over 6 h, less what a MoveAxis on axis 0 moved, turns the side over. It is not predicted from the hour
  angle there: past the meridian that would reverse the guide sense after any centring jog. The watch runs until 5 s
  after the stop (stop, AbortSlew, cap or GOTO), and the next Dec PulseGuide or MoveAxis reads `:GR# :GD#` (and `:CY#`)
  first, refused `DriverException` when the mount does not answer; so do a Sync, a clock and a site write, which end
  the watch. While the jog is watched, after its stop too, a `:CY#` angle is served for its own poll tick only.
  `TODO(rainbowastro-hw):` the RA jump at the pole was seen on the fake only (protocol section 9 item 16).
  `clear_session_state_locked()` forgets the side (disconnect, connect, abandoned connect). The same helper
  decides the Dec wire direction (Motion, below), so the two agree. `Action("motionsafety")` reports
  `pier_side_source` `mechanical` only while the reading is held, `ha_model` while the side is remembered, predicted or unknown
  (`pier_side_mechanical_locked()`, from the held frame).
  `TODO(rainbowastro-hw):` `:CY#`/`:CG3#` were seen on the RST-135 only (protocol section 9 item 16), and which ASCOM
  label goes with which branch awaits ConformU's extended SideOfPier read tests (item 11).
- `TrackingRate`: `CT0` sidereal, `CT2` lunar, `CT1` solar (not the DriveRates order). `CT3`, the handset's user
  rate, has no DriveRates value: the getter refuses `InvalidOperation` saying so, and the driver never selects
  `:CtU#`. No rate offsets (`CanSetRightAscensionRate`/`CanSetDeclinationRate` false).

#### Motion

- GoTo while a GoTo, Park or FindHome runs: refused `InvalidOperation`. Completion comes from `MM` events and the
  `:CL#` poll, attributed by wire sequence so an event read before a dispatch never lands it. A `:Q#` the driver sends
  during its own GoTo expects one `MME` and consumes it. `TODO(rainbowastro-hw):` the `MML`/`MMU`/`MME` codes and
  whether a refused GoTo answers at once (protocol section 9 item 8).
- A move counts as the start of a GoTo, Park or FindHome only from the first position its body reads after the dispatch
  (`WatchProgress::moved()`), never from the last polled frame: that frame can be from before a stop.
- SlewSettleTime (#3909, decision 0022 rule 6): `land_motion()` does the landing work first (Tracking back on, `:CY#`,
  the position), ends the GoTo and starts a `util::SlewSettle`; the body does not wait. In the settle time the mount is
  at rest: only `Slewing`, SetPark (refused, #3921), PulseGuide (refused, below) and a synchronous
  slew's wait read it. AbortSlew, a slew, Park, FindHome, Unpark, MoveAxis (rate 0 too) and the end of the session clear it. A refused command, a Sync and a Tracking write do not. A PulseGuide
  of any duration is refused `InvalidOperation` and sends nothing, so the settle time runs in full (owner decision,
  2026-12-24, [ascom-contract](ascom-contract.instructions.md#slewsettletime-all-telescope-drivers)). Before the
  landing the refusals above and below stay.
- MoveAxis: one continuous `AxisRates` range per axis, 0.1x sidereal to the `:CU3#` max preset. A rate that is not
  exactly a preset is written into the matching preset slot (`:Cu0=D.D#` up to 1x, else `:Cu1=`-`:Cu3=` as an integer
  multiple of sidereal, nearest representable value, logged at INFO) and selected; the value read at connect is
  written back when that axis's motion ends (stop, abort, supersede, failure, a Disconnect whose stop was confirmed), and the
  next Connect restores a value a lost link left behind before it reads the presets. The speed select (`:RG#`,
  `:RC#`, `:RM#`, `:RS#`) is global: a jog or pulse that needs another speed than the one the other axis is using is
  refused `InvalidOperation` before anything is sent; the same speed is shared. A pulse with Tracking off is refused
  too (#3909, `PulseGateChecks`), but not while a GOTO, a jog or another pulse of the driver runs. `TODO(rainbowastro-hw):` whether
  `:Cu1=`-`:Cu3=` persist in flash (protocol section 9 item 19).
- A Disconnect, a device removal and a service shutdown stop a running MoveAxis or pulse (#3904,
  `stop_axes_before_close_locked()`): the axis's own stop (`:Qe#:Qw#` or `:Qs#:Qn#`), never the `:Q#` that would end a
  GOTO, Park or FindHome, which run on. The stops have no reply, so one `:AT#` behind them tells whether the mount
  still answers, and Tracking goes back to what it was. Then the written presets are restored: a write to the selected
  preset retimes an axis that still moves. A stop that did not go out, an unanswered `:AT#`, or a poll that was
  already failing owes the stop to the next Connect (`relink_stop_`), and the presets wait for that Connect too. So does
  a stop of a time limit that is not verified, also after a renewal that cannot be sent: it gives the running jog a new
  limit, and `limit_stop_unverified_` keeps what the old one knew until a MoveAxis is sent. A `MoveAxis(axis, 0)` that
  cannot be sent leaves the old limit as it is. The stop that then ends such a jog is owed as well
  (`owe_second_limit_stop_locked()`, #4396), because no check follows it: that of `MoveAxis(axis, 0)`, the axis stop
  that a GOTO, Park or FindHome sends first, and the stop of a new limit that cannot start. A jog that ends before its
  limit owes nothing. Every `:Q#` for a motion is owed from its send until a check verifies it,
  status polls show the mount at rest after a stop that went out, or the mount accepts a GOTO, Park or FindHome
  (`stop_motion_wire_locked()`, #4029).
  An `AbortSlew` while only a guide pulse runs sends and checks its `:Q#`, but owes it only when that check fails: the
  pulse ends by itself, and the next Connect would stop a GOTO that another client started since
  (`stop_to_owe_locked()`, #4122). A pulse whose turn-off did not go out counts as a motion there.
  A Park asked for again ends the record too, but not before the park slew has gone out: until then the owed stop is the
  one of the GOTO that the Park replaces. The
  Disconnect waits behind one exchange, not the rest of a poll tick, and a silent mount costs it one `:AT#` timeout.
  `TODO(rainbowastro-hw):` checked on the fake only.
- Guide rate: one value for both axes (`:Cu0=`, 0.1x to 1.0x sidereal); a write to either axis sets both, and a write
  is refused while a pulse or a slow jog uses that slot. The presets count in the vendor's 15"/s, but the argument
  bound's 1.0x is ASCOM's 15.0411"/s (the Celestron and SynScan constant), so a client's 1.0x is accepted and goes out
  as `:Cu0=1.0#`. PulseGuide is host-timed on its axis and ends with that axis's own stop, tried three times; a
  turn-off that never goes out is kept on `IsPulseGuiding` (the axis may still move) until the next command on that
  axis or a reconnect. A pulse first puts back a `CU0` a MoveAxis left written (an AbortSlew whose stop check did
  not verify), and refuses if it cannot. `TODO(rainbowastro-hw):` the 15 ms minimum pulse from the user manual
  (1-14 ms are sent).
- North/South: `:Ms#`/`:Mn#` are mechanical Dec-axis directions. North is `:Ms#` on the `pierWest` branch and `:Mn#`
  on `pierEast` (`dec_wire_direction()`), for PulseGuide and for MoveAxis axis 1; RA (`:Me#` east/RA+, `:Mw#`) does
  not depend on the side. Hardware: RST-135 ConformU 2026-12-21, firmware 260319, 46 N, `:Ms#` raised Dec at hour
  angles -9 and -3 (`pierWest`) and lowered it at +9 and +3 (`pierEast`), and `:Mn#` did the reverse (that run's driver
  sent `:Ms#` for every North pulse); the vendor (always `:Ms#`) and INDI (always `:Mn#`) are each right on one side.
  MoveAxis is sky-referenced (a positive axis-1 rate raises Dec on both sides), as for Sky-Watcher and iOptron
  ([ascom-contract](ascom-contract.instructions.md#rainbow-astro-moveaxis-signs-pr-3622)). Without `:CY#`/`:CG3#` the
  branch is the side last read or predicted (SideOfPier, above). Only while the side is unknown even from the hour angle (no
  site or no mount clock as well), a Dec pulse or an axis-1 MoveAxis is refused `DriverException` naming
  `:CY#`/`:CG3#` before anything is sent; RA motion still runs. That branch holds
  while the mount tracks across the meridian and through a Sync, so a guide session keeps its Dec sense. The fake moves Dec by the same rule (`FakeRainbowAstroMount::set_pier_side_override()` pins a branch).
  `TODO(rainbowastro-hw):` PulseGuide North/South and MoveAxis axis 1 are unverified south of the equator (protocol
  section 9 item 11). The northern rule is applied there; the connect logs one WARN when the mount reports a negative
  latitude, and a client's negative SiteLatitude write logs one INFO (decision 0007 rule 9; the next connect reads
  that site back and logs the WARN).
- AbortSlew sends `:Q#` before any check that can fail, verifies the stop and restores tracking from `:AT#`; on an
  idle mount (no stop check) and for a MoveAxis stop of an idle axis, `:AT#` is read and `:CtA#` sent when the stop
  dropped Tracking. A kept motion failure (a GOTO, Park or FindHome error, a MoveAxis cap, a stop that is not verified
  or whose check did not start, #4146) is raised by `Slewing` until the next motion command of any kind, or a
  reconnect. A latched link fault is raised before it.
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
- Sync (`:Ck`) has no reply: it is confirmed by reading the position back, and `:CG3#` is re-read after it (the
  old offset is dropped before the `:Ck`, see SideOfPier) and published together with the `:CY#` read behind it; a Sync never changes a remembered or predicted pier side.
  `CanSetPierSide` is false. `DestinationSideOfPier` validates its arguments, then predicts with the hour-angle rule
  (`util::pier_side_for_hour_angle`): a target east of the meridian lands `pierWest`, one on or west of it `pierEast`,
  from the local sidereal time of the mount clock (`utc_offset_`) and the mount's site. Without the site or the mount
  clock it refuses `InvalidOperation` naming `SiteLongitude` or `UTCDate`
  ([decision 0019](../../docs/decisions/0019-connect-without-site.md)), like `SiderealTime`; a poll fault refuses it
  like the writers. Hardware: the RST-135 ConformU 2026-12-21, firmware 260319 GoTos to hour angles -9/-3 and +9/+3 landed on opposite sides.
  `TODO(rainbowastro-hw):` a target past the meridian but inside the handset meridian limit, and `:Af1#` (protocol
  section 9 item 36). `:Af#` (the vendor's forced-flip flag) is never sent.

#### Site and clock

There are no latitude or longitude fields: the driver reads the site from the mount (`:Gt#`, `:Gg#`; longitude is
West-positive on the wire). The mount has no elevation, so `SiteElevation` is host-side: the optional `siteElevation`
field (meters, -300 to 10000, the setter's range) seeds it at construction, and it is unset (`InvalidOperation`,
decision 0019) when nothing gave one. A client write replaces it and, unless the device's `learnSiteFromClient` is
false, is saved into the device config (#444), so it survives a restart: ConformU's `SiteElevation` test writes 0 m
there. Set the real elevation in the web form (and check it before a ConformU run). A persisted value out of range is
dropped with a warning and leaves it unset. The UTC offset is seeded from the mount's clock (`:GC#`, `:GL#`, `:GG#`; `:GG#`'s sign is inverted against
the handset) ([decision 0014](../../docs/decisions/0014-utc-offset.md)). `:GC#` is read before and after `:GL#`, and
`:GL#` again when the two dates differ, so a read across the mount's local midnight never pairs the old date with the
new day's time. Host time is written (`:SG`, `:SC`, `:SL`)
only while the shared host-clock trust allows it. `TODO(rainbowastro-hw):` whether pointing uses the mount clock and
the inverted `:SG` sign (protocol section 9 item 22).

#### Configuration

Fields are in `AlpacaCore/src/vendors/rainbowastro/rainbowastro_fields.h`: `connectionType` (auto, serial, network),
`portPath`, `host`, `tcpPort`, `mountIndex` (not on the form), `model` (exact names, never a prefix match: the
vendor driver reselects `MC700GE` as `MC700GEII`), `siteElevation` (optional, a blank form box leaves it unset),
`parkAltitude`, `parkAzimuth`, the optics and the shared motion limits. The raw `CommandBlind`/`CommandBool`/`CommandString` members are not forwarded in v1 (the base class
refuses them), so there is no raw-motion switch.
