# Rainbow Astro RST / MC mounts (HUBO-i controller): protocol summary

Clean-room reference for an AlpacaBridge Telescope driver. Written in our own words from
behavioural analysis of the vendor ASCOM driver and from published references. No vendor or
INDI/INDIGO code is reproduced; short literal command strings are protocol facts.

## 1. Sources and status

**Status: everything in this document is "per vendor driver, unconfirmed on hardware" until it
is validated on a bare mount.** The only exceptions are items marked **[H]**. Those were seen
in real RST-135 traffic (firmware 220406) published in INDI issue #1932. Even they are
confirmed on one model and one firmware only.

Evidence tags used below:

| Tag | Meaning |
| --- | --- |
| [V] | Read directly from the vendor driver's behaviour (decompiled HUBO-i ASCOM V2.1.2) |
| [I] | Inferred from the vendor driver (what the code implies, not what it states) |
| [D] | Vendor protocol document "RainbowAstro Mount Protocol" (revisions 191217 and 200629) |
| [H] | Seen in real hardware traces (INDI issue #1932 logs, RST-135, fw 220406; AlpacaBridge ConformU 4.5.3 run, RST-135, fw 260319, USB, site 46 N, 2026-12-21) |
| [X] | INDI or INDIGO only |
| [U] | Unconfirmed: the sources disagree, or the claim could not be verified |

Primary source:

- Vendor ASCOM driver **HUBO-i ASCOM V2.1.2** (Rainbow Robotics). Installer
  `HUBO-i_ASCOM_V2.1.2.exe`, SHA-256
  `20184c4c2c7b8a4f1b2b67f7ec5213b04c2e2bc0a7aa7f11f838cb0550976277`. It contains a local COM
  server (`ASCOM.HUBOI.exe`, which holds all wire I/O) and the ITelescopeV3 shim
  (`ASCOM.HUBOI.Telescope.dll`). Its changelog (`Readme.txt`) runs from v1.4.4 (2018-09-04) to
  V2.1.2; WiFi support and the RST-135 arrived in v1.4.8, the local COM server in v2.0.0. Both
  assemblies carry AssemblyVersion 2.0.x, so the version the driver reports is "2.0". The
  driver is proprietary, so we use it as a behavioural reference only and copy no code.

Secondary references:

- Vendor protocol PDFs. They are published only in the INDIGO repository (I found no copy on
  rainbowastro.com):
  - https://github.com/indigo-astronomy/indigo/blob/master/indigo_drivers/mount_rainbow/RainbowAstro_191217.pdf (firmware 190402 or later)
  - https://github.com/indigo-astronomy/indigo/blob/master/indigo_drivers/mount_rainbow/RainbowAstro_200629.pdf (firmware 200625 or later)
- INDI driver (LGPL-2.1+): https://github.com/indilib/indi/blob/master/drivers/telescope/rainbow.cpp and `rainbow.h`
- INDI issue #1932, which has the real RST-135 debug logs: https://github.com/indilib/indi/issues/1932 (e.g. https://github.com/indilib/indi/files/12618897/log_05-32-49.txt)
- INDIGO driver (INDIGO license; its README says it was developed and tested against a simulator only): https://github.com/indigo-astronomy/indigo/blob/master/indigo_drivers/mount_rainbow/indigo_mount_rainbow.c
- Vendor firmware and software page, with per-model firmware tables and ASCOM release notes: https://www.rainbowastro.com/software-2/
- RainbowAstro user-group supplementary manual (limits, WiFi/USB exclusivity, 15 ms minimum guide pulse).

## 2. Models and per-model differences

The mount never reports its model. The vendor driver takes the model from a user-chosen list
(default `RST-135`) [V]. The one per-model switch in the whole driver is an "RST series" flag. It
adds the `:GH#` (home sensor) and `:CT#` (temperature) polls and shows the GUI Home button [V].
Nothing else changes per model: not the command set, AxisRates, limits, the Can* flags, or
AlignmentMode (always German polar).

| Model | Vendor "RST series" flag | `:GH#` / `:CT#` polled | GUI Home | Latest firmware on vendor site | Notes |
| --- | --- | --- | --- | --- | --- |
| RST-135 | yes | yes | yes | 260319 | 220406 seen on hardware [H] |
| RST-135E | yes | yes | yes | 260319 | added in ASCOM V2.0.13; "pulse guide bug of RST-135E" fixed in V2.0.14, but V2.1.2 has no RST-135E-specific code [V] |
| RST-150H | yes | yes | yes | 210728 (separate WiFi and non-WiFi builds) | |
| RST-300 | yes | yes | yes | 260319 | fw 220406 changed motor gain, so the mount must be re-initialised [D-site] |
| RST-400 | yes | yes | yes | 260319 (went from 200828 straight to 260319) | |
| MC700GEII | yes | yes | yes | shares the RST-400 row on the site | named "MC" but in the RST group |
| RST-1500 | yes | yes | yes | not on site | vendor driver list only |
| RST-2000F | yes | yes | yes | not on site | vendor driver list only |
| MC200GE / MC300GE / MC500GE / MC700GE / MC1300GE | no | no | hidden | not on site | ASCOM FindHome still sends `:Ch#` to these [V]; does homing exist on these? [U] |

Model quirks to keep in mind:

- The vendor setup dialog reselects the saved model by case-insensitive prefix match. A saved
  `MC700GE` therefore comes back as `MC700GEII`, which silently turns on the RST polls [V].
  AlpacaBridge should store an exact enum.
- The model choice takes effect only after the vendor server process restarts [I].
- `:AS#` returns a 6-digit serial number (`:AS135339#` on an RST-135 [H]). Its prefix may encode
  the model [U]. The vendor driver never sends `:AS#`.
- Which optional diagnostics a mount answers (`:Cv#`, `:CT#`, `:CP#`, `:GY#`, `:GH#`, `:CY#`,
  `:CG3#`) may vary by model or firmware. INDIGO probes each one at connect [X]. We should do
  the same, and not key them only on model.

## 3. Transport

### Serial (USB)

- USB appears as a virtual COM port (FTDI-class) [D].
- **115200 baud** [V][D][X]. The vendor sets only the port, the speed and a 50 ms receive
  timeout [V]. Framing therefore falls to the library defaults: **8N1, no flow control**. No
  source states this explicitly [I].
- DTR/RTS: the vendor relies on the ASCOM.Utilities.Serial defaults, which this source does
  not show. RTS may default off [U]. Whether toggling DTR resets the controller is unknown [U].
- USB and WiFi are mutually exclusive: only one is active at a time, and each runs either the
  Rainbow or the LX200 protocol, chosen on the handset under Menu/Communication [D].
- Vendor serial reader [V]: one dedicated thread calls "receive until `#`" with the 50 ms
  timeout; a timeout is swallowed and the read retried, so a quiet line just spins. It does
  **not** synchronise on `:`. Whatever precedes the frame (the bare `1` ack, a partial frame) is
  stripped afterwards by the prefix resync described under Framing.
- Vendor writes are fire-and-forget: the serial path calls the transmit method with no lock
  (a locked send-and-receive helper exists but is never called). The poll thread, the
  pulse-stop threads, the GUI and every COM call write concurrently [V].

### WiFi (TCP)

- The vendor uses a plain TCP client to the **fixed address 192.168.5.1, port 7100** (the
  mount's own access point). It has no host or port setting [V]. INDIGO's default port is also
  7100 [X]. The vendor speaks the **Rainbow protocol over TCP**, the same as over serial [V].
- The vendor sets no socket timeouts and no keepalive, and flushes after every write [V]. The
  connect call has no timeout of its own (OS default), and a failure only shows a "WiFi connect
  fail" message box [V].
- Vendor WiFi reader [V]: it discards every byte up to the next `:`, then collects bytes up to
  `#`, busy-polling with 10 ms sleeps and **no timeout**. The `:` sync means the bare `1` ack
  after `:Sr`/`:Sd` is dropped at the transport layer on WiFi. A half-open socket blocks the
  reader forever.
- The transport choice is a persisted flag (WiFi = 1, USB = 0) set in the setup dialog; the
  setup dialog stores the COM port as the literal `WiFi` in WiFi mode [V].
- Whether the mount can join a station network on another IP is unknown. The handset displays
  an IP and port, but that is documented for the LX200/SkySafari setup [U].

### Framing

- Commands are ASCII: `:` + command letters + fixed-width arguments + `#`. They are
  case-sensitive. Field widths must be kept, and DEC/ALT always carry an explicit `+`/`-` [D].
  The document asks readers to tell digit `0` from letter `O` (`:CHO#` versus `:CH0#`) [D].
- Replies to queries are `:` + echoed command letters + payload + `#`, for example
  `:GR21:12:12.7#` [D][H].
- **Exception:** `:Sr` and `:Sd` acknowledge with a single unterminated `1`. INDI reads one
  byte. INDIGO strips leading `1`s because the ack can be glued to the front of the next
  frame [D][H][X]. The vendor survives it on serial only because its parser resyncs on known
  prefixes (it strips `#` and a leading `:`, then cuts the frame at the earliest of 26 known
  reply prefixes), and on WiFi because its reader skips to the next `:` [V]. Frames whose prefix
  is not in that list (for example `CL`, `AH`, `GC`, `GG`) are silently dropped [V].
- **Unsolicited frames:** `:MMx#` (end of a GoTo), `:CHx#` (end of homing) and `:CM...#`
  (alignment result) arrive asynchronously. They can land in the middle of poll traffic. On a
  real RST-135, an `:MME#` arrived where the reply to `:GA#` was expected [H]. **The driver must
  dispatch on the reply prefix**, with no strict request/reply pairing and no input flush that
  could discard these frames.
- Decimal separator on the wire is always `.`. The vendor formats outgoing numbers with the
  Windows current culture: a latent bug that sends `,` on fr/de locales [V]. This affects
  `:Sr`, `:Sd`, `:Sa`, `:Sz`, `:Ck`, `:CN` and `:Cu0=`. Its reply parsing, by contrast, is pinned to
  en-US, which is probably what the V2.0.12 "French Windows" fix changed. We must always emit
  `.`.
- Do not append `\r`. INDI does, and fw 220406 tolerates it [H], but it is not in the
  document.
- The vendor document's examples show stray spaces before `#` (`:SrHH:MM:SS.S #`). Real
  traffic has none [D][H]. Send no spaces.

### Timeouts and timing

- Observed round trips on USB are 1 to 25 ms, typically about 15 ms. One `:AT#` at connect
  took about 81 ms [H].
- RST-135 ConformU 2026-12-21, firmware 260319 (USB to the server, WiFi from ConformU) [I]:
  inferred from ConformU's own member timings, which cover a whole setter and the WiFi hop
  (AlpacaBridge logged no exchanges: TRACE was off during that run). Divided by the queries
  each member sends, the site read-back `:Gt#`/`:Gg#` after `:St`/`:Sg` came to about 55 to
  60 ms per query, the clock read-back `:GC#`/`:GL#`/`:GG#` after `:SG`/`:SC`/`:SL` about 50 ms,
  and the sync read-backs `:GR#`/`:GD#`/`:CG3#`/`:CY#` 15 to 20 ms.
- Measured at TRACE (RST-135E, firmware 260319, USB, 2026-12-21) [H]: almost every reply takes
  15 ms. Two are slow: `:Gt#` read back after a `:St` write took 85 to 95 ms, and `:GC#` 136 to
  142 ms on the first clock read of a connect or after a clock write (15 ms otherwise). So a set
  command does slow the next read of that value.
- ConformU 4.5.3 (macOS client) marked its second `Tracking Write` line at 0.10 to 0.13 s (FAST)
  in nearly every run [H]. That line is mislabelled: it times the first `TrackingRates` read,
  about 1 s after the tracking restore. In the three runs of 2026-12-22 the request reached the
  server 109 to 113 ms after ConformU started its timer and was answered within a few ms, with no
  exchange waiting. `CanMoveAxis`, `Connected` and `Description` were marked once each. The time
  is outside the driver (§9 item 37). The committed report run had none.
- A per-command reply deadline of 250 to 500 ms is reasonable. INDIGO uses 0.2 s per frame and
  INDI 3 s [X].
- Vendor pacing [V]: 20 ms between connect-time setup commands. In polling, 50 ms after every
  command on USB and 100 ms on WiFi, plus 100 ms per cycle. That gives a cycle of about 750 ms
  (USB, RST, 13 commands) or 1.4 s (WiFi, RST); without the RST-only `:GH#`/`:CT#` it is 11
  commands, about 650 ms (USB) or 1.2 s (WiFi).
- Outside the poll loop the vendor inserts **no gap** [V]: `:Sr…#`, `:Sd…#`, `:MS#` go out back
  to back without waiting for the `1` acks; likewise `:Sz…#`, `:Sa…#`, `:MA#` (ASCOM slew and
  park), `:CuN=…#` + `:Rx#` + `:Mx#` (MoveAxis), and `:RG#` + `:Mx#` (PulseGuide). Only the GUI
  Park button puts 100 ms between `:Sa` and `:Sz`. All of these can also interleave with poll
  commands, since nothing serialises the writers. If the vendor driver works in the field, the
  controller tolerates this [I], but whether it ever drops such commands is unknown [U]. INDIGO
  concatenates several commands in one write, but was only tested on a simulator [X].
- Vendor liveness watchdog [V]: only a `GR` reply resets it. After 11 consecutive poll cycles
  with no `GR` (about 8 s USB, 15 s WiFi) the vendor stops its threads but leaves Connected true
  with stale values. AlpacaBridge should instead report link loss through the normal link-health
  path. A write exception in the poll loop just sleeps 1 s and carries on [V].

### Connect handshake and firmware gate

Vendor connect sequence [V]. Every command is written blind, nothing is read back, and there is
a 20 ms gap between commands:

1. `:AU#` (USB) or `:AW#` (WiFi): force the interface mode.
2. `:AR#`: force the Rainbow protocol.
3. `:SPH#`, then `:SPE#`: purpose unknown, no reply parsed [U].
4. `:CU0#`: read the guide rate.
5. Start the receive thread and the poll thread, then `:CR#` (auto-resume state), `:AV#`
   (firmware), and `:CU0#` to `:CU3#` (speed presets), still 20 ms apart and interleaved with
   the first poll commands.

The receive thread only starts after step 4, so any replies to steps 1 to 4 sit in the OS
buffer and are parsed later (the first `:CU0#` reply is the only one the vendor understands).
`:AV#` is shown in the GUI event log and nothing else [V].

The vendor never checks the `:AV#` reply and has no identity gate. It treats the port being open
as "connected" [V]. INDIGO writes `:AU#:AR#` or `:AW#:AR#`, then sends `:AV#` up to 3 times and
accepts the connection only on a reply starting `:AV` [X]. A mount left in LX200 mode does not
answer `:AV#` [X].

Firmware gate:

- `:AV#` returns `:AVyymmdd#`, for example `:AV220406#` [H]. The vendor never checks it.
- The required minimum differs by source [U]:
  - Vendor readme: V.200605.
  - Protocol PDF 200629: 200625 or later for `:AU/:AW/:AL/:AR`, date/time and UTC-offset
    commands, the per-axis stops `:Qn/:Qs/:Qe/:Qw`, `:CN`, and `:CU1-3`/`:Cu1-3`.
  - Vendor website: 200828 for "forcibly change USB/WiFi mode and protocol" on
    RST-150H/300/400.
  - `:CL#` needs 190322 or later. The 191217 document applies to 190402 or later.

Recommendation: require an `:AV` reply as the handshake, parse it as YYMMDD, and gate features
at 200625. Show the version in the description and web UI, never in DriverInfo (AlpacaBridge
rule).

### Mode and protocol commands

| Command | Effect | Notes |
| --- | --- | --- |
| `:AU#` | USB interface on | blind; is it persisted across power cycles? [U] |
| `:AW#` | WiFi interface on | blind [U] |
| `:AR#` | Rainbow protocol | blind |
| `:AL#` | LX200 protocol | documented [D]; the vendor never sends it |
| `:SPH#`, `:SPE#` | unknown | sent by the vendor at every connect; may change persistent state [U] |

## 4. Command reference

"Vendor" means the command appears in the vendor driver. "INDI"/"INDIGO" means it is used by
those drivers. Replies are shown with their frame. "blind" means no reply is parsed by anyone.

### Identity, mode and housekeeping

| Command | Args encoding | Reply | Purpose | Models | Source |
| --- | --- | --- | --- | --- | --- |
| `:AV#` | none | `:AVyymmdd#` | firmware version | all | vendor, INDI, INDIGO, [D][H] |
| `:AS#` | none | `:ASnnnnnn#` | serial number (undocumented) | RST-135 seen | INDI [H] |
| `:AU#` / `:AW#` | none | blind | select USB / WiFi | fw ≥ 200625 (or 200828) | vendor, INDIGO, [D] |
| `:AR#` / `:AL#` | none | blind | select Rainbow / LX200 protocol | fw ≥ 200625 | vendor (`:AR#` only), [D] |
| `:SPH#`, `:SPE#` | none | blind | unknown setup | all? | vendor only [U] |
| `:CR#` | none | `:CRX#` auto-resume off / `:CRR#` on | auto-resume state (undocumented); only logged, no set command in the vendor | all? | vendor [V] (reply decoding is in its parser) |

### Position and time

| Command | Args encoding | Reply | Purpose | Models | Source |
| --- | --- | --- | --- | --- | --- |
| `:GR#` | none | `:GRHH:MM:SS.S#` | RA (JNow) | all | all, [D][H] |
| `:GD#` | none | `:GDsDD*MM'SS.S#` | Dec | all | all, [D][H] |
| `:GA#` | none | `:GAsDD*MM'SS.S#` | altitude | all | all, [D][H] |
| `:GZ#` | none | `:GZDDD*MM'SS.S#` (unsigned, 0 = N, 90 = E) | azimuth | all | all, [D][H] |
| `:GL#` | none | `:GLHH:MM:SS#` | local **time** per [D][H]; the vendor GUI shows it as "LST" | all | vendor, INDI, INDIGO |
| `:GS#` | none | `:GSHH:MM:SS(.S)#` | sidereal time (undocumented) | ? | vendor parser only; it is never sent in practice [U] |
| `:Gt#` | none | `:GtsDD*MM'SS(.S)#`, N positive | site latitude | all | all, [D][H] |
| `:Gg#` | none | `:GgsDDD*MM'SS(.S)#`, **West positive** | site longitude | all | all, [D][H] |
| `:StsDD*MM'SS#` | integer seconds, sign always present | blind | set latitude | all | vendor, INDI, [D] |
| `:SgsDDD*MM'SS#` | `+` = West, `-` = East | blind | set longitude | all | vendor, INDI, [D] |
| `:GC#` / `:SCMM/DD/YY#` | date | `:GCMM/DD/YY#` / blind | local date | fw ≥ 200625 | INDIGO, [D][H] |
| `:SLHH:MM:SS#` | time | blind | set local time | fw ≥ 200625 | INDIGO, [D] |
| `:GG#` / `:SGsHH#` | hours, **sign opposite to the handset** (GMT+9 is `-09`) | `:GGsHH#` / blind | UTC offset | fw ≥ 200625 | INDIGO, [D][H] |

### Status and diagnostics

| Command | Args | Reply | Purpose | Models | Source |
| --- | --- | --- | --- | --- | --- |
| `:AT#` | none | `:AT0#` off / `:AT1#` on | tracking state | all | all, [D][H] |
| `:Ct?#` | none | `:CT0#` sidereal, `:CT1#` solar, `:CT2#` lunar, `:CT3#` user | tracking rate | all | vendor, INDIGO, [D] |
| `:CL#` | none | `:CL0#` idle / `:CL1#` slewing or parking | slew status poll | fw ≥ 190322 | INDIGO, [D]; vendor never uses it |
| `:GH#` | none | `:GHO#` found / `:GH0#` not yet or RA failed / `:GH<#` Dec failed | homing result or home sensor | RST series (vendor) | vendor, INDIGO, [D] |
| `:AH#` | none | `:AH0#` not homing / `:AH1#` homing | homing in progress | all [D] | nobody uses it |
| `:GY#` | none | `:GY` + flag chars; char 0 = TCS, 2 = Dec motor, 3 = RA motor; `O` = OK; char 1 unknown | health (undocumented) | probe | vendor, INDIGO |
| `:CP#` | none | `:CP<dec%>\|<ra%>#` floats | motor power, **Dec first** | probe | vendor, INDI, INDIGO |
| `:CT#` | none | `:CT<board>\|<ra>\|<dec>#` floats, °C | temperatures (undocumented) | RST series (vendor) | vendor, INDI, INDIGO |
| `:Cv#` | none | `:Cv<volts>#` | input voltage (undocumented) | probe | vendor, INDI, INDIGO |
| `:CY#` | none | `:CYsDDD.DD/sDDD.DD#`: Dec-axis angle, `/`, RA-axis angle (degrees) | mechanical axis angles (undocumented) | RST-135 [H] | vendor, INDI, INDIGO |
| `:CG3#` | none | `:CG3sDDD.DDDD#` | Dec-axis alignment offset (undocumented) | RST-135 [H] | vendor, INDI, INDIGO |

### Motion

| Command | Args encoding | Reply | Purpose | Models | Source |
| --- | --- | --- | --- | --- | --- |
| `:SrHH:MM:SS.S#` | zero-padded, 1-decimal seconds | unterminated `1` | target RA | all | all, [D][H] |
| `:SdsDD*MM:SS.S#` | sign always; `:` before seconds per [D][H]; vendor sends `'` | unterminated `1` | target Dec | all | all |
| `:MS#` | none | nothing now; later `:MM<c>#` | GoTo RA/Dec | all | all |
| `:SasDD*MM:SS.S#` | sign always (vendor sends `'`) | blind | target altitude | all | all |
| `:SzDDD*MM:SS.S#` | 3-digit degrees (vendor sends `'`) | blind | target azimuth | all | all |
| `:MA#` | none | later `:MM<c>#` | GoTo alt/az (also used for park) | all | all |
| `:MM<c>#` (mount → host) | `0` done, `L` below lower limit, `U` above upper limit, `E` cancelled by user | unsolicited | end of GoTo | all | [D][H] (`MM0`, `MME`) |
| `:Q#` | none | blind; a running GoTo then sends `:MME#` [H] | stop slew, homing and moves (global) | all | all |
| `:Qn#` `:Qs#` `:Qe#` `:Qw#` | none | blind | stop Dec−, Dec+, RA+, RA− | fw ≥ 200625 | INDI, INDIGO, [D]; vendor never uses them |
| `:Ms#` `:Mn#` `:Me#` `:Mw#` | none | blind | move Dec+, Dec−, RA+, RA− at the selected rate until stopped | all | all ([D] naming; see §8 for N/S) |
| `:RG#` `:RC#` `:RM#` `:RS#` | none | blind | select rate: guide (Cu0), centering (Cu1), find (Cu2), max (Cu3) | all | all |
| `:Ch#` | none | later `:CHO#` ok / `:CH0#` RA failed / `:CH<#` Dec failed | find mechanical home | all (vendor GUI: RST only) | all, [H] (`CHO` after 17.5 s) |
| `:CkDDD.DDDsDD.DDD#` | RA in **degrees** (hours × 15) `000.000`, Dec `+00.000` | none per [D] | sync | all | all |
| `:CNDDD.DDDsDD.DDD#` | same as `:Ck` | `:CM...#` per vendor: no `F` and length > 2 means success; char 1 = matched-star count [V] | sync and add alignment point | fw ≥ 200625 | vendor, INDI, [D] |
| `:Af1#` / `:Af0#` | none | blind | force a pier flip on the next GoTo / clear it (undocumented) | all? | vendor only [U] |

### Tracking and rates

| Command | Args encoding | Reply | Purpose | Models | Source |
| --- | --- | --- | --- | --- | --- |
| `:CtA#` | none | maybe an echo `:CTA#` [I] | tracking on; also "unpark" | all | all, [D] |
| `:CtL#` | none | maybe an echo [I] | tracking off | all | all, [D] |
| `:CtR#` `:CtS#` `:CtM#` | none | maybe an echo [I] | sidereal / solar / lunar | all | vendor, INDIGO, [D] (INDI wrongly uses `:CtL#` for lunar) |
| `:CtU#` | none | blind | user rate (guide speed used as tracking rate) | all | [D]; INDI only |
| `:CU0#` | none | `:CU0=D.D#` (× sidereal), e.g. `:CU0=0.8#` [H] | read guide speed | all | all |
| `:Cu0=D.D#` | 0.1 to 1.0 × sidereal, 1 decimal | blind | set guide speed (one value for both axes) | all | all; the vendor's MoveAxis can also write it for rates below 1 × sidereal (only reachable when `CU1` < 1 ×); the vendor never range-checks it (§6) |
| `:CU1#` `:CU2#` `:CU3#` | none | `:CUn=DDDD#`, e.g. `:CU3=1500#` `:CU2=0100#` `:CU1=0020#` [H] | read centering / find / max speed (× sidereal) | doc fw ≥ 200625 | all |
| `:Cu1=DDDD#` `:Cu2=DDDD#` `:Cu3=DDDD#` | 4 digits, zero-padded, × sidereal, truncated not rounded; vendor writes exactly `:Cu3=2000#` for any rate ≥ 8.3333 °/s | blind | overwrite a speed preset | doc fw ≥ 200625 | vendor, INDI |

**Count:** 73 distinct host-to-mount command strings. 59 of them appear in the vendor driver,
and 14 are documented or used only by INDI/INDIGO: `:AL :AS :GC :SC :SL :GG :SG :AH :CL :Qn :Qs
:Qe :Qw :CtU`. The mount also sends 3 unsolicited message types: `MM`, `CH` and `CM`.

## 5. Status and polling

### What the vendor polls

The vendor polls continuously, in this order [V]:

`:GR# :GD# :GA# :GZ# :GL# :GY#`, then `:GH#` (RST series only), `:CP#`, then `:CT#` (RST series
only), then `:Cv# :CY# :AT# :Ct?#`.

It does **not** poll `:CL#`, `:CG3#` or `:GS#`.

Recommended AlpacaBridge poll:

- **Fast set (about 1 s):** `:GR# :GD# :CL# :AT#`.
- **Slow set (about 5 s):** `:GA# :GZ# :CY# :Ct?#`, plus whichever of `:GY# :CP# :CT# :Cv# :GH#`
  answered the probe at connect.
- **At connect, and after each sync:** `:CG3#`.

### Field decoding

- **RA:** hours + minutes/60 + seconds/3600, with seconds as a float. Wrap once into [0, 24).
  `:GR#` resolves 0.1 s of time (about 1.5″ at the equator), coarser than ConformU's 0.07 s
  PulseGuide RA tolerance: a one-step flicker can raise an ISSUE ("East-West movement ... RA
  change 0.10") after a Dec pulse that did not move RA (RST-135 ConformU 2026-12-21, firmware 260319 [H]).
  The committed RST-135E report ran with ConformU's pulse guide tolerance at 2 arcsec (0.134 s of
  RA) for this reason; no Rainbow command reports RA finer than `:GR#` (vendor PDFs 191217 and
  200629, INDI and INDIGO: `:CY#` is 0.01° and the sync input `:Ck` 0.001°, both coarser).
  The vendor wraps only values > 24 or < 0, so an exact 24.0 survives as 24.0 [V]. INDIGO wraps
  too, which suggests the mount can report values outside the range [X].
- **Dec / Alt / Lat / Long:** take the sign from the **first character**, never from the parsed
  integer, so that `-00*30'..` decodes as −0.5° [V]. The vendor takes the positive branch only
  for a literal `+`; anything else (including an unsigned `45*..`) goes down the negative branch
  and decodes wrongly (45° − minutes − seconds) [V]. We should accept `+`, `-` and unsigned.
  - Dec beyond ±90 is mirrored back over the pole (x > 90 becomes 180 − x) [V][X].
  - Az is unsigned.
  - Longitude is West-positive on the wire; negate it for ASCOM.
- **Robustness:** never let one bad or short reply stop polling. The vendor kills both I/O
  threads on any exception other than a number-format error or a read timeout: an out-of-range
  RA/Dec/Alt/Az/Lat/sidereal value, a frame too short for its fixed-position substrings (`GL`,
  `GY`, `GH`, `CY`, `CG3`), or a `:CP#` motor power outside 0 to 100 (it is pushed straight into a
  0-100 GUI progress bar). A malformed number is logged and skipped [V].
- **Tracking:** `:AT0#` is off and `:AT1#` is on. Compare the payload character exactly. The
  vendor treats "contains `0` anywhere" as off, which is fragile [V].
- **Tracking rate:** `CT0`/`CT1`/`CT2`/`CT3` mean sidereal / solar / lunar / user. **Prefix
  collision:** the temperature reply also starts with `CT`. Classify a `CT` frame by the
  outstanding request or by the presence of `|`, not by its first digit. The vendor tests
  `CT0`..`CT3` first, so an unsigned board temperature starting with 0, 1, 2 or 3 is misread as
  sidereal, solar, lunar or user. Worse, the misread updates its GUI rate combo box, whose
  change handler writes `:CtR#`, `:CtS#` or `:CtM#` back to the mount [V]. A board at 10.0 to
  19.9 °C thus forces solar tracking and 20.0 to 29.9 °C lunar, every poll cycle. The vendor
  adds a `+` itself when displaying positive temperatures, which suggests the mount sends them
  unsigned [I]; the V2.0.16 changelog line "Fixed a bug changing the tracking rate in SharpCap"
  may be related [U].
- **Tracking rate to ASCOM:** the vendor reports `CT3` (user) as sidereal [V].
- **Health:**
  - `:GY#`: chars 0, 2 and 3 must be `O` for TCS, Dec motor and RA motor; char 1 is unknown.
  - `:CP#`: Dec% then RA%.
  - `:CT#`: board, RA, Dec in °C.
  - `:Cv#`: volts.

  These are good `DeviceState`/description telemetry candidates. Formats come from parsers
  only, never from a hardware trace [U].
- **Pier side:** in `:CY#`, chars 0 to 6 are the Dec-axis angle, char 7 is `/`, and chars 8 to 14
  are the RA-axis angle [H].
  - Side is **pierWest** if (Dec-axis angle − `CG3` offset) > 90, else **pierEast**. This rule
    is Rainbow's own and agrees across the vendor driver, INDI and Rainbow's email [V][H].
  - The same branch decides which way `:Ms#`/`:Mn#` move Declination (§6 MoveAxis, §8 item 1).
    Tracking turns only the RA axis, so it never changes the branch; a GoTo, a flip or a Dec
    move past the pole does.
  - AlpacaBridge: while the mount has not answered `:CY#` or `:CG3#` (an MC model may never
    answer them, §9 item 16; a re-read after a move or a sync failed), the side and the Dec
    sense are the ones **last read**. When none was read this session they are predicted from
    the hour angle of the served RA on the mount clock and site (the DestinationSideOfPier
    rule), with one WARN per connection. Without a reading they are predicted again only when a
    GoTo, Park or FindHome ends: landed (a flip the mount chose itself included), or failed or
    stopped after the mount was seen moving, from the RA held then. Tracking past the meridian
    therefore keeps the side, as the mount does; a prediction made again on every read would
    flip SideOfPier and the Dec guide sense at hour angle 0. A Dec MoveAxis through a pole turns
    the side over: the RA of `:GR#` then reads 12 h away (geometry, seen on the fake only [U]).
    A sync moves no axis, and an RA MoveAxis and pulse guiding keep the side too. A slew the
    driver did not command (the handset's) can leave the side wrong until the next driver slew or
    reading. A `:CY#`/`:CG3#` reading always wins; a disconnect forgets the side. With no site
    or no mount clock either, SideOfPier is unknown (−1) and Dec motion is refused. The
    `motionsafety` action reports `pier_side_source` `mechanical` only while the reading is
    held, `ha_model` otherwise. A `:CG3#` the connect missed is asked again in the slow poll
    tier (every fifth poll, every 60th after three misses) until it answers; until then the
    side is predicted when the site and mount clock are known.
  - The vendor computes it against an offset of 0 until a client first reads SideOfPier,
    because it only sends `:CG3#` then [V]. Read `:CG3#` at connect.

### Completion detection

| Operation | Primary signal | Backstop | Notes |
| --- | --- | --- | --- |
| GoTo (`:MS#`, `:MA#`) | unsolicited `:MM<c>#`: `0` ok; `L`/`U` limit refusal; `E` cancelled | `:CL#` going 1 → 0, ignoring a `CL0` that arrives before the first `CL1` of a new GoTo; plus a deadline (INDIGO uses 600 s) | The vendor relies on `MM` alone and has no timeout [V]. It clears Slewing on **any** `MM` code, then, for `MM0` only, waits 1 s on its receive thread (stalling all reply parsing) before setting AtPark [V]; no settle requirement is documented. |
| Park | `MM0` after the park `:MA#` | same as GoTo | AtPark is host-side only; the mount has no park state query [D][X]. |
| Abort | `:Q#` → `:MME#` [H] | `:CL0#` | The vendor's AbortSlew does not clear Slewing, so a lost `MME` leaves it stuck [V]. Clear it ourselves once the stop is confirmed. |
| Home | unsolicited `:CHO#` / `:CH0#` / `:CH<#` | `:AH#` going 1 → 0, then `:GH#` for the result | 17.5 s observed [H]. The vendor waits with no timeout [V]; use a deadline. It treats any `CH` payload other than `O` as failure, sets AtHome only on `CHO`, and clears Slewing 1 s after any `CH` frame. Its `:GH#` decoding likewise checks only for `O` [V]. The homing dialog's progress bar is cosmetic (it loops every 60 s); its Cancel button sends `:Q#` [V]. |
| Tracking | `:AT#` poll | n/a | |
| Sync / alignment | `:CN` gives `:CM...#`; `:Ck` gives none | n/a | The vendor waits a fixed 1 s and never checks the result [V]. |

## 6. Behaviours

### Slew

- Sequence: `:Sr…#` (consume the `1` ack), `:Sd…#` (consume the `1` ack), then `:MS#`. The
  outcome arrives later as `MM`.
- Coordinates are **JNow**. The vendor reports EquatorialSystem = topocentric and sends ASCOM
  values unconverted [V].
- The vendor sends no tracking or rate command before a GoTo. INDIGO sends `:CtA#` first [X].
- Formatting rules to apply:
  - Carry rounding into the next field: never send `60.0` seconds. The vendor can [V]; INDI
    fixed this [X].
  - Fold RA 24.0 to 0.
  - Take the Dec sign from the value, so 0.0 goes out as `+`. The vendor sends `-00*00'00.0`
    for 0.0 [V], which is harmless but odd.
- Alt/Az slew: `:Sa…#` and `:Sz…#` (no replies, in either order), then `:MA#`. The vendor
  accepts altitude 0 to 90 and azimuth 0 to 360 only.
- The firmware refuses targets outside the handset's altitude limits with `MML`/`MMU`. The
  vendor ignores those codes [V]; we must surface them as a failed async operation.
- Before every RA/Dec GoTo, the vendor may send `:Af1#` or `:Af0#` (see Pier side below).

### Sync

- `:Ck` + RA in **degrees** (`000.000`) + Dec (`+00.000`) + `#`. Example:
  `:Ck082.500-20.250#` for RA 5.5 h, Dec −20.25°. Fold RA × 15 ≥ 359.9995 to 0 [X].
- `:CN` with the same format adds an alignment-model point and answers with `CM`. The vendor
  chooses between `Ck` and `CN` with a GUI radio button that defaults to 1-star sync [V].
  AlpacaBridge should use `:Ck` for SyncToCoordinates.
- Changelog V2.0.10 says the sync or alignment model shifts the `CG3` offset, so re-read `:CG3#`
  after a sync. AlpacaBridge drops the pre-sync offset when that re-read fails (no reply or a
  bad frame; a lost link fails the sync), and the pre-sync `:CY#` angle when that one does. The
  side stays as it was before the sync until the poll reads the missing value again (§5).

### Abort

`:Q#` is a **global** stop: slews, homing, manual moves and guide motion. A running GoTo answers
with `:MME#` [H]. Whether `:Q#` also stops sidereal tracking is unknown [U]. On firmware 200625 or
later, use the per-axis stops for MoveAxis(0) and to end pulses, and keep `:Q#` for AbortSlew.

### MoveAxis and rates

- Direction (vendor): primary + is `:Me#`, primary − is `:Mw#`, secondary + is `:Ms#`,
  secondary − is `:Mn#` [V]. On hardware (RST-135 ConformU 2026-12-21, firmware 260319, 46 N) `:Ms#`
  raised Dec at hour angles −9 and −3 (pierWest) and lowered it at +9 and +3 (pierEast); `:Mn#`
  the reverse [H]. `:Ms#`/`:Mn#` are mechanical Dec-axis directions, so the vendor's MoveAxis is
  sky-correct on pierWest only. AlpacaBridge keeps MoveAxis sky-referenced (positive secondary
  raises Dec on both sides): `:Ms#` on pierWest and `:Mn#` on pierEast. ConformU checks only
  that the axis moves and stops, so the MoveAxis sign has no direct hardware check yet [U].
- The rate comes from the preset registers: Guide `Cu0` (0.1 to 1.0 × sidereal), Center `Cu1`,
  Find `Cu2`, Max `Cu3` (all × sidereal; 1 × = 15″/s = 0.0041667°/s). Read them with `:CU0#` to
  `:CU3#` at connect.
- Vendor AxisRates: three discrete points (min = max) at the `CU1`, `CU2` and `CU3` speeds [V].
- Vendor MoveAxis validation [V]: |rate| above the `CU3` speed, or non-zero below the `CU1`
  speed, gives InvalidValue. If the `CU` replies never arrived, both limits are 0 and every
  non-zero rate is refused.
- For any rate that is not a preset, the vendor **rewrites a preset register** and never
  restores it or refreshes its cache [V]. The register is chosen by band, in °/s:
  ≥ 8.3333 → `:Cu3=2000#` + `:RS#`; ≥ 2.5 → `:Cu3=` + `:RS#`; ≥ 0.8333 → `:Cu2=` + `:RM#`;
  ≥ 0.0041667 (1 ×) → `:Cu1=` + `:RC#`; below that → `:Cu0=D.D#` (the **guide** rate) + `:RG#`,
  which the minimum check makes reachable only when `CU1` < 1 ×.
  Values are × sidereal, truncated. Whether those writes persist in flash is unknown [U].
- The vendor's preset match is an exact floating-point comparison against °/s values that are
  computed only inside its AxisRates constructor. Until a client has called AxisRates, every
  rate misses the presets and takes the rewrite path [V].
  - **Recommendation:** advertise only the discrete preset rates (and the guide rate as a fourth
    point if wanted), reject anything else with InvalidValue, and never write `:Cu1-3=`. Discrete
    Rate entries with min = max are legal under ASCOM.
- MoveAxis(axis, 0) stops that axis: `:Qe/:Qw` or `:Qn/:Qs` on fw ≥ 200625, otherwise `:Q#`.
  `:Q#` also stops the other axis. The vendor's rate-0 path sends `:Q#` and clears Slewing, even
  when a GoTo is running (the `:Q#` aborts it) [V].
- A vendor MoveAxis with a non-zero rate clears AtPark host-side and sets Slewing; it checks
  neither Slewing nor pulse guiding first [V]. On axis 2 it writes the rate commands before
  throwing InvalidValue [V].
- Vendor GUI hand-control buttons [V]: Up `:Ms#`, Down `:Mn#`, Left `:Me#`, Right `:Mw#`, each
  preceded by the rate select chosen in the GUI (default Max, `:RS#`); releasing the button sends
  the global `:Q#`.

### Park, unpark and set park

- The mount has **no native park command and no park state** [D][X][V]. Park is an alt/az GoTo
  (`:Sa`, `:Sz`, `:MA#`) to a host-stored position. AtPark becomes true on `MM0`.
- Vendor defaults: Park1 Alt 0 / Az 270 (default slot), Park2 Alt 0 / Az 180, Park3 Alt 0 / Az
  90 [V]. These match the handset "Parking 1 Default" for EQ-north (Az 270 / Alt 0) since
  firmware 201218 [D-site].
- The RST home position is Alt 0 / Az 270 too: counterweight down, saddle turned 90° (not toward
  the pole), so the tube points at the equator six hours west, on the horizon. At home the
  RST-135E reads `:GA-00*00'01.0#` and `:CY+000.00/+000.00#` [H], and tracking from there takes it
  further below the horizon. ConformU fails any negative Altitude, so a run starts above it.
- The vendor sends the stored display string, so a trailing `"` goes out on the wire
  (`:Sa+00*00'00.0"#`). Do not copy this; send the clean format.
- The vendor's park-position dialog always stores the altitude with `+` (no negative park
  altitude), and by off-by-one checks it rejects minutes ≥ 59 and seconds ≥ 59.9 [V]. ASCOM Park
  uses the default slot from the setup dialog, not the one highlighted in the GUI [V].
- The vendor does not turn tracking off after a park. INDIGO sends `:CtL#` [X]. **Recommend
  sending `:CtL#` after `MM0`**: ASCOM expects no motion while parked, and whether the mount
  stops tracking after `:MA#` is unknown [U].
- Unpark is `:CtA#` (tracking on), with no separate wire command [D][V].
- SetPark: the vendor copies the current Alt/Az display text and sends nothing [V]. We should
  store the numeric alt/az from `:GA#/:GZ#` in config.
- AtPark is in memory only in the vendor and is false after a restart [V]. We should persist
  the park state, since the mount cannot report it.

### Home

- `:Ch#` starts homing. It completes asynchronously with `CHO` (ok), `CH0` (RA failed) or
  `CH<` (Dec failed).
- The vendor document notes that homing can fail when started far from home, and a retry
  succeeds [D].
- `:AH#` and `:GH#` give in-progress status and the result. AtHome is a host latch in all
  drivers [V][X]. Clear it on any motion; the vendor forgets to on MoveAxis and PulseGuide [V].
- Cancel homing with `:Q#`.
- Whether MC-series (non-RST) mounts can home at all is unknown [U].

### Tracking and rates

- `:CtA#` turns tracking on and `:CtL#` turns it off. `:AT#` reads the state.
- `:CtR#` sidereal, `:CtS#` solar, `:CtM#` lunar, `:CtU#` user. `:Ct?#` reads the rate back.
- King rate: no command, so it is not supported.
- RA/Dec rate offsets are not supported: the protocol has no rate-offset command [V][D].
- The vendor's TrackingRates lists only sidereal, yet its setter accepts lunar and solar [V].
  We should list sidereal, lunar and solar.
- The mount may echo set commands as `:CTx#`; the vendor ignores `CTL/CTA/CTR/CTS/CTM/CTU`
  frames [I]. Our dispatcher must tolerate and drop these.

### Pulse guide and guide rates

- The protocol has no timed pulse. The host sends `:RG#`, then `:Ms#`, `:Mn#`, `:Me#` or
  `:Mw#`, times the pulse itself, and stops it [V][D][X]. The vendor note says "For auto guide
  use :RG#, manual move and stop slewing protocol" [D].
- The vendor stops every pulse with the global `:Q#`, so an overlapping RA pulse and Dec pulse
  cut each other short [V]. **Use the per-axis stops on fw ≥ 200625** (`:Qn/:Qs` for Dec,
  `:Qe/:Qw` for RA). Below that firmware, serialise RA and Dec pulses or accept the truncation.
- The supplementary manual suggests 15 ms as the minimum working pulse.
- The vendor maps guideNorth to `:Ms#`, guideSouth to `:Mn#`, guideEast to `:Me#` and
  guideWest to `:Mw#` [V]. INDI has N/S the other way round; see §8.
- RST-135 ConformU 2026-12-21, firmware 260319, USB, 46 N [H]: `:Ms#` raised Dec at hour angle −9 and −3 (pierWest)
  and lowered it at +9 and +3 (pierEast), by the full 75″ of each pulse; `:Mn#` the reverse.
  `:Me#`/`:Mw#` raise/lower RA on both sides. So `:Ms#`/`:Mn#` are mechanical Dec-axis
  directions: north is `:Ms#` on pierWest and `:Mn#` on pierEast. The vendor (always `:Ms#`) and
  INDI (always `:Mn#`) are each right on one side. The southern hemisphere is untested [U]:
  PulseGuide North/South and MoveAxis on the Dec axis are unverified south of the equator.
  AlpacaBridge applies the same rule there and logs one WARN at connect when the mount reports
  a southern site, and one INFO when a client writes a southern SiteLatitude (§9 item 11).
  Without the `:CY#`/`:CG3#` reading, the side that picks the direction is the one last read
  or predicted (§5), so a pulse after tracking past the meridian keeps its sense.
- The vendor times each pulse on its own thread by spinning on the millisecond tick counter,
  so on Windows the pulse length is quantised to the scheduler tick [I]. An out-of-range
  Direction (≥ 4) sends `:RG#`, starts no stop thread, and leaves IsPulseGuiding stuck true [V].
- There is one guide rate for both axes: `:Cu0=D.D#`, range 0.1 to 1.0 × sidereal [D], read back
  with `:CU0#`. GuideRateRightAscension and GuideRateDeclination therefore map to the same value.
- Do not switch tracking to `:CtU#` before guiding. INDI does this, and it looks like an INDI
  bug [X].

### Site and time

- Latitude: `:Gt#` / `:St±DD*MM'SS#`.
- Longitude: `:Gg#` / `:Sg±DDD*MM'SS#`, **West positive**.
- The vendor's Location dialog uses `*` before the seconds (`DD*MM*SS`) where the ASCOM path
  uses `'` [V]. Whether the firmware accepts both is unproven, because nobody reads an ack [U].
  Use the documented `'` form.
- Elevation is never sent to the mount [V].
- The vendor never sets the date or time. Its UTCDate returns the PC clock and refuses a
  set [V].
- Firmware ≥ 200625 offers `:SC`, `:SL` and `:SG`. Note that `:SG` takes the UTC offset with the
  sign **inverted** relative to the handset. INDIGO sets the time with these [X]. Follow
  AlpacaBridge's existing mount-clock policy; whether the mount uses its own clock for GoTo
  pointing is unknown [U].
- SiderealTime: the vendor computes it on the PC (NOVAS, from SiteLongitude) [V]. That is fine
  to copy in spirit, using our own astronomy code.

### Pier side and forced flip

- SideOfPier get: from `:CY#` and `:CG3#`, as described in §5; without them, the side
  AlpacaBridge last read or predicted (§5).
- The vendor's SideOfPier set acts only when pierEast is requested while the mount is West. It
  then sends `:Af1#` if the RA-axis angle > −90, else `:Af0#`, and re-slews to the current
  RA/Dec. Requesting pierWest is a silent no-op [V].
- Before each RA/Dec GoTo, the vendor sends `:Af1#` if its GUI "Force pier flip" box is
  checked. Otherwise it sends `:Af0#` if the RA-axis angle ≤ 90 and the flag was previously on.
  `:Af1#` is sticky [V].
- Per changelog v2.0.1, with `:Af1#` set, a target that has not yet crossed the meridian is
  reached through an early flip [V].
- `:Af` is undocumented: its persistence and exact semantics are unknown [U].
- DestinationSideOfPier is not implemented by the vendor, and the protocol has no prediction
  query [V]. AlpacaBridge predicts with the hour-angle rule (a target east of the meridian lands
  pierWest, one on or west of it pierEast) from the mount clock and site. On the RST-135 (fw
  260319), GoTos to hour angles −9/−3 and +9/+3 left the mount on opposite sides: the
  pulse-guide N/S sense flipped with the hour-angle sign [H]. Unknown: the side of a GoTo to a
  target past the meridian but inside the meridian limit, and with `:Af1#` set [U] (§9 item 36).
- Handset limits [D-manual]:
  - Upper and lower limits (integer degrees) apply to GoTo and tracking.
  - The meridian limit applies to tracking only.
  - Tracking stops at a limit.
  - A GoTo slightly past the meridian limit flips the mount by itself.
  - There is no command to read or set these limits.

## 7. Vendor ASCOM surface (ITelescopeV3, as shipped)

| Member | Vendor behaviour | ASCOM / AlpacaBridge expectation |
| --- | --- | --- |
| Name / Description | both "Hubo-i" | Name = brand + model ("Rainbow Astro RST-135"); paths and state go in Description |
| DriverVersion / Info | "2.0" (from the assembly version, not 2.1.2) | ours |
| InterfaceVersion | 3 | Alpaca v4 surface per AlpacaBridge |
| AlignmentMode | German polar, for every model | same |
| EquatorialSystem | topocentric (JNow) | same |
| DoesRefraction | false; set throws | same |
| CanFindHome | true (all models) | true only where homing is confirmed (RST series) [U] |
| CanPark / CanUnpark / CanSetPark | true | true |
| CanPulseGuide / CanSetGuideRates | true | true |
| CanSetPierSide | true, but pierWest is a silent no-op | Make it a real flip both ways, or false. ConformU will exercise it. |
| CanSetRightAscensionRate | **true, but the setter throws** (vendor bug) | false |
| CanSetDeclinationRate | false | false |
| CanSetTracking | true | true |
| CanSlew / CanSlewAsync / CanSlewAltAz / CanSlewAltAzAsync | true | true (async only, per the AlpacaBridge async contract) |
| CanSync | true | true |
| CanSyncAltAz | false; SyncToAltAz throws | false |
| CanMoveAxis | axes 0 and 1 true; axis 2 false | same |
| AxisRates | 3 discrete points from `CU1-3`; all zero if `CU` was not received; an axis value > 2 gives a null collection | discrete presets; out-of-range axis gives InvalidValue |
| MoveAxis | any rate between `CU1` and `CU3` accepted by rewriting presets (a rate below 1 × would rewrite the guide rate, reachable only when `CU1` < 1 ×); rate 0 sends a global `:Q#` and clears Slewing; axis 2 with rate 0 sends `:Q#` with no error | reject non-preset rates; per-axis stop; axis 2 gives InvalidValue first |
| TrackingRates | sidereal only | sidereal, lunar, solar |
| TrackingRate get | last `Ct?#` reply (corrupted by the `CT` temperature collision); `CT3` user rate reported as sidereal | cached from the poll, classified correctly |
| TrackingRate set | `:CtR/:CtM/:CtS`; King gives NotImplemented | same, with InvalidValue for King |
| Tracking get | blocking `:AT#`; 1 s timeout reads false | cached value; a link loss is an error, never a silent false |
| Slewing | host latch; AbortSlew does not clear it | clear it on confirmed stop; a failed GoTo keeps its error until the next command (async FAQ rule) |
| SlewSettleTime | get and set throw | implement as a host-side settle |
| SlewToCoordinates / Target / AltAz (sync) | busy-spin, no timeout | V4: async variants only |
| AbortSlew | throws while parked; sends `:Q#` | same |
| Park | no guards; async; AtPark set on `MM0`; no tracking off | add `:CtL#`; surface `MML/MMU/MME` as a failure |
| Unpark | `:CtA#`, no guards | same |
| SetPark | copies display text | store numeric alt/az |
| AtPark | memory only | persist |
| FindHome | blocking modal dialog; can spin forever (sets Slewing before checking the link) | async with a deadline |
| AtHome | host latch, not cleared by MoveAxis or PulseGuide | clear on any motion |
| PulseGuide | refused while parked or slewing; no Duration or Direction check (Direction ≥ 4 leaves IsPulseGuiding stuck true); global `:Q#` stop | per-axis stops; range-check Duration and Direction |
| IsPulseGuiding | can be wrong when pulses overlap on the same axis | per-direction tracking |
| GuideRateRA / Dec | one shared `Cu0` value; 1 s timeout reads 0; set divides °/s by 0.004167 and sends `:Cu0=` with no range check | shared value, cached; InvalidValue outside 0.1 to 1.0 × sidereal |
| SideOfPier get | blocking `:CG3#` + `:CY#`; timeout gives unknown (−1) | cached from the poll |
| DestinationSideOfPier | MethodNotImplemented | the hour-angle rule on the mount clock and site (no prediction from the mount; limits in §6) |
| SiteLatitude / SiteLongitude get | blocking round trip; timeout **overwrites the cache with 0.0** | cached; read at connect |
| SiteElevation | local setting only | config field `siteElevation` or a client write; unset throws InvalidOperation |
| SiderealTime | PC NOVAS + longitude (blocks on `:Gg#`) | host computation from cached longitude |
| UTCDate | PC clock; set throws | per AlpacaBridge clock policy |
| Connected | port-open state; no handshake; WiFi path: the socket is opened without bumping the ref count, so the count stays 0, the connect handshake and polling never start, and each further client connect opens a new socket over the old one [V] (the V2.0.15 "WiFi connect" fix predates this build); serial open errors swallowed (message box only) | `AsyncConnectable` with `:AV#` handshake; errors raised |
| NotConnected | only the Command* methods check it | every member throws NotConnected while disconnected |
| CommandBlind / Bool / String, Action | not implemented | same |
| Aperture*, FocalLength | not implemented | same |

## 8. INDI / INDIGO versus vendor disagreements

| # | Topic | Vendor | INDI | INDIGO | Recommendation |
| --- | --- | --- | --- | --- | --- |
| 1 | N/S direction | North = `:Ms#` (pulse, MoveAxis +, GUI Up) | North = `:Mn#` (moves and guiding) | North = `:Ms#` (it "fixed a swap", but only against its simulator) | Pick per pier side from the `:CY#`-less-`:CG3#` branch: north is `:Ms#` on pierWest and `:Mn#` on pierEast (hardware-confirmed north, RST-135 ConformU 2026-12-21, firmware 260319). Each source is right on one side only. |
| 2 | Lunar tracking | `:CtM#` | `:CtL#` (that is tracking off: INDI bug) | `:CtM#` | vendor / [D] |
| 3 | Sd/Sa/Sz seconds separator | `'` | `:` | `:` | Use `:` per [D]: it is hardware-proven [H]. The vendor form is the fallback. |
| 4 | Pulse / MoveAxis stop | always global `:Q#` | always per-axis `:Qx#` (no firmware check) | per-axis on ≥ 200625, `:Q#` below | INDIGO's approach |
| 5 | Slew completion | `MM` only, no timeout | `MM` read after flushes (can be lost) | `MM` + `:CL#` backstop + 600 s deadline | INDIGO's approach; never flush input |
| 6 | Connect | blind `:AU/:AW` + `:AR` + `:SPH` + `:SPE`, no `:AV` check | `:AV#` only | `:AU/:AW` + `:AR`, then `:AV#` retry ×3 | `:AU/:AW` + `:AR`, then a required `:AV#`. Skip `:SPH/:SPE` until their meaning is known, or include them if the hardware needs them [U]. |
| 7 | Tracking after park | not turned off | not turned off | `:CtL#` after `MM0` | `:CtL#` after park |
| 8 | Tracking after an alt/az slew | unchanged | re-enables `:CtA#` | assumes unchanged | Measure on the rig; for SlewToAltAz, leave tracking as ASCOM says (the client controls it) |
| 9 | Date/time | never set | read only | sets `:SC/:SG/:SL` on ≥ 200625 | AlpacaBridge clock policy; mind the inverted `:SG` sign |
| 10 | `:GL#` meaning | shown as "LST" | local time | local time | local time ([D][H]: `:GL04:32:42#` together with `:GG+07#`) |
| 11 | CT reply classification | prefix digit first (collision bug) | separate request | uses `\|` | request context plus `\|` |
| 12 | `:CG3` format | `sDDD.DDDD` only | same | also accepts `=` | vendor (no evidence for `=`) |
| 13 | `\r` after `#` | none | appended | none | none |
| 14 | `:Cu1-3=` padding | 4 digits | unpadded `%g` | n/a | 4 digits per [D]; avoid writing at all (§6) |
| 15 | Guide prep | `:RG#` before every pulse | `:RG#` only if not already selected; switches tracking to `:CtU#` | `:RG#` + move | `:RG#` before each pulse (cheap and safe); never `:CtU#` |
| 16 | Firmware minimum | readme V.200605; no check | none | gates at 200625 | gate features at 200625; warn below; record that the site says 200828 for some models |
| 17 | Unterminated `1` ack | absorbed by prefix resync | reads 1 byte | strips leading `1` | explicitly consume an optional `1` after `:Sr/:Sd`, tolerating it glued to the next frame |
| 18 | WiFi endpoint | fixed 192.168.5.1:7100 | none | configurable, default port 7100 | configurable host, default 192.168.5.1:7100 |
| 19 | Concurrency guards | GoTo refused while pulse guiding; pulse refused while slewing; MoveAxis unguarded | n/a | all motion kinds mutually exclusive | INDIGO-style exclusivity plus the AlpacaBridge per-link I/O lock (the vendor writes from many threads without a lock) |

General rule used here: on framing and command spelling the vendor wins. INDI/INDIGO and the
hardware traces win on quirks the vendor masked or got wrong: lost async frames, per-axis stops,
the `:GL#` meaning, and the `CT` collision.

## 9. Open questions / TODO for hardware

Run all motion checks on a bare mount only.

1. Do `:AU#`, `:AW#`, `:AR#`, `:SPH#` or `:SPE#` return anything? What do `:SPH#` and `:SPE#`
   do, and are any of these five persisted across power cycles?
2. What does the mount speak before `:AR#`? If it is in LX200 mode, what does a probe see?
   (This affects auto-detect.)
3. What is the real firmware minimum per model (200605 / 200625 / 200828)? What happens below
   it?
4. Does the FTDI link need DTR/RTS in a particular state? Does opening the port reset the
   controller?
5. What inter-command gap is required? Can several commands be concatenated in one write?
6. WiFi: is 192.168.5.1:7100 AP-only, or does station mode exist? Is the framing identical over
   TCP (leading `:` on every reply)?
7. Do set commands (`:Sa`, `:Sz`, `:St`, `:Sg`, `:Ck`, `:Ct*`, `:Cu*`, `:Af`, `:Q`, `:MS`,
   `:MA`) return acks or `:CTx#` echoes?
8. Confirm the `MM` codes `L`/`U`/`E`. Is a rejected GoTo answered immediately with `MML/MMU`?
   Does `:Q#` always produce `MME`?
9. Does the park `:MA#` always end with `MM`? What is the tracking state after a finished `:MA#`,
   and after `MML`/`MMU`/`MME`?
10. Does `:Q#` stop sidereal tracking? Does it stop both axes? Do the per-axis stops affect only
    their own axis?
11. Physical sense of `:Ms#` versus `:Mn#` on both sides of the pier (§8 item 1). Northern half
    answered (RST-135 ConformU 2026-12-21, firmware 260319, 46 N): `:Ms#` raises Dec on pierWest and lowers it on
    pierEast. Still open: the southern hemisphere, where PulseGuide North/South and MoveAxis
    on axis 1 are unverified (the driver applies the northern rule and logs one WARN at connect
    for a southern site; if the firmware does not mirror the Dec axis there, both are
    reversed), and which ASCOM label goes with which side (confirm with ConformU's extended
    SideOfPier read tests, which that run left off).
12. Is `CH` sent only at the end of homing? Are there failure payloads beyond `CH0`/`CH<`? Do
    `:AH#` and `:GH#` behave as documented? What does `:Ch#` do on MC-series mounts?
13. `:Ct?#` reply set: is `CT3` the `:CtU#` user rate? What is the `CTU` echo?
14. `:CT#` temperature format: signed or unsigned (the collision risk)? The vendor's display
    code adding its own `+` hints unsigned. Does a rig running the vendor driver at a board
    temperature of 10 to 29.9 °C really get switched to solar or lunar tracking?
15. Real formats of `:Cv#`, `:CP#` and `:GY#` (char 1 of `GY`), and which models answer them.
16. Confirm `:CY#` and `:CG3#` on models other than the RST-135 (fw 220406 and 260319); a
    model that never answers them gets the hour-angle prediction for SideOfPier and the Dec
    sense (§5), right after a driver GoTo and wrong after a handset slew to the other side
    until the next driver GoTo, Park or FindHome. On such a model, jog Dec through the pole on a
    bare mount: does `:GR#` jump by 12 h there (the driver turns the side over on that jump), or
    does `:GD#` go past 90 with the RA unchanged (item 17; the driver then keeps the old side)?
    What does `:CY#` read past the visible pole of a southern site? Find the meaning and persistence of
    `:Af1#`/`:Af0#`, and the flag state after a power cycle.
17. Under what conditions does the mount report RA outside [0, 24) or |Dec| > 90?
18. Seconds width of `:GR`, `:GD`, `:GA`, `:GZ`, `:Gt` and `:Gg` on older firmware.
19. Do `:Cu1=` to `:Cu3=` writes persist in flash and overwrite the handset speeds?
20. Accepted `:Cu0=` range and format. Minimum effective pulse length (the manual says 15 ms).
    What did the RST-135E pulse-guide fix change?
21. Is there any way to query the park state or the altitude/meridian limits?
22. Does the mount use its own clock or date for pointing? Should we set `:SC/:SL/:SG`, and is the
    inverted `:SG` sign confirmed?
23. Is `:GS#` sidereal time? Does `:GL#` return local time on all firmware?
24. Older-firmware acceptance of the `:` seconds separator in `:Sd/:Sa/:Sz` versus the vendor's
    `'`, and of the vendor GUI's `DD*MM*SS` site form.
25. Model identification: does the `:AS#` serial prefix encode the model?
26. Did firmware 260319 (2026-06-27) change the protocol? Ask Rainbow Astro support
    for a revision newer than 200629.
27. Exact `:CN#` → `CM` reply layout; does `:Ck#` ever reply?
28. Is any settle delay needed after `MM0`?
29. Does the vendor V2.1.2 WiFi connect really never start polling (the `s_z` ref-count path
    stays 0), or is that a decompiler artifact? This only matters for interpreting vendor-side
    bug reports.
30. Does `:AT#` ever return anything other than `AT0`/`AT1`?
31. Can any position reply (`GD`, `GA`, `Gt`, `Gg`) arrive without a sign? The vendor would
    decode an unsigned positive value as negative.
32. Can `:CP#` report more than 100 % or a negative value? Either kills the vendor's I/O.
33. What is the `:CR#` auto-resume feature (resume tracking after power loss?), and is there a
    command to set it? The vendor only reads it.
34. Does `:Cu0=` accept values below 0.1 or above 1.0, and what does the firmware do with them?
    The vendor's guide-rate setter sends whatever the client asks.
35. On serial, does a 50 ms receive timeout in the middle of a frame lose the partial frame?
    (ASCOM.Utilities.Serial behaviour, relevant only to interpreting vendor logs.)
36. GoTo pier choice: does a GoTo to a target past the meridian but inside the handset's
    meridian limit keep the current side (like OnStepX "Best") or flip? What is the side after a
    GoTo with `:Af1#` set? Run ConformU with the extended SideOfPier read tests on a bare mount.
37. Answered by the TRACE runs of 2026-12-21 (§3 Timeouts and timing): `:AT#` takes 15 ms, a
    read-back after a set command up to 142 ms. ConformU's 0.10 to 0.13 s marks (its second
    `Tracking Write` line, which times the first `TrackingRates` read, in nearly every run;
    `CanMoveAxis`, `Connected` and `Description` once each) had no exchange waiting in the
    driver. The time is in a macOS ConformU client or the network, the logs cannot say which;
    a run on the board would show whether it remains.
