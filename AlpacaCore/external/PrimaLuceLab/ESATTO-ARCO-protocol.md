# PrimaLuceLab ESATTO + ARCO serial protocol

What the `primalucelab` drivers send, and where each fact comes from. PrimaLuceLab publishes no
protocol document. Two sources, neither copied, both read:

- **Vendor driver** (primary for framing and the focuser): PrimaLuceLab "PLL ASCOM Focuser v3.7"
  (ESATTO software package 3.7, 10/09/2025), local server `ASCOM.ArcoEsatto.exe` (class
  `SharedResources`) and `ASCOM.ArcoEsatto.Focuser.dll`, read from the IL. The installer is Inno
  Setup 6.5, which innoextract 1.9 cannot unpack: the single `zlb\x1a` chunk at offset 1207296 is raw
  LZMA1 (5-byte props), and each .exe/.dll carries Inno's x86 call filter (innoextract
  `inno_exe_decoder_5200`, flip_high_byte), which has to be undone before the .NET metadata parses.
  The rotator assembly was not read.
- **INDI** (primary for the ARCO, cross-check for the focuser): `drivers/focuser/primalucacommandset.cpp`,
  `esatto.cpp` and `esattoarco.cpp` (LGPL-2.1+, master of 2026-12-04).

Where the two differ on framing or commands, the vendor driver wins; INDI's documented quirks are kept.
What the rig showed (ESATTO 2" LP with an ARCO 2", ESATTO 2", SESTO SENSO 3 and SESTO SENSO 3 SC) is in the
"Observed" sections at the end. What is still marked **unconfirmed** was not seen on those units.

## Link

- The ESATTO's USB-C port: a Silicon Labs CP210x USB-UART bridge (the package ships the CP210x VCP
  driver), 115200 8N1, no handshake. The vendor driver uses 500 ms read and write timeouts.
- The ARCO has no USB port of its own: it plugs into the ESATTO's rotator port and is reached over the
  ESATTO's link. One serial link, two devices (`MOT1` the focuser, `MOT2` the rotator).
- The CP210x is a common chip (mount adapters, other astro gear), so the scan probes every CP210x port
  with `MODNAME` and keeps the ones answering `ESATTO`.

## Framing

- A request is one compact JSON object rooted at `req`, then CRLF (vendor driver; INDI writes no
  terminator, so the firmware evidently also parses on the closing brace).
- A reply is one line ending in CRLF. The vendor driver removes the markers `#GS!`, `#GR!` and `#GW!`
  wherever they appear in the line before parsing. INDI skips whole lines starting `ERR:` (firmware
  warnings before the reply), and treats a reply containing `Error:` as a refusal. The driver does all
  three.
- The vendor driver discards pending input before each request and holds one lock per port for the
  exchange (the shape every AlpacaBridge serial link already has).
- The reply mirrors the request under `res`:
  `{"req":{"get":{"MOT1":{"ABS_POS_STEP":""}}}}` -> `{"res":{"get":{"MOT1":{"ABS_POS_STEP":12345}}}}`.
  The vendor driver reads `RES.<VERB>.<PATH>` with keys compared upper-case; a missing value is an error.
  A get of a key the firmware does not know answers `{"res":{"get":{"MOT1":{"ERROR":"..."}}}}` (INDI).
- `set` and `cmd` answer the string `done` when accepted. The driver accepts a `done` anywhere under
  `res.<verb>.<node>` (for `GOTO`, the vendor driver's path puts it at `res.cmd.MOT1.GOTO`) and treats an
  `ERROR` there, above it or in a line that is no `res` as a refusal.
- Some readings arrive as JSON strings (`NTC_T`, `EXT_T`, `VIN_12V`). The driver reads a number or a
  numeric string alike.

## Unit (node-less)

| Key | Use |
| --- | --- |
| `MODNAME` | model: `ESATTO2`, `ESATTO3`, `ESATTO35LP`, `ESATTO4` (vendor table); the 2" LP's string is **unconfirmed** (INDI tells a low-profile model by `LP` in it). An error reply means "Serial device unknown" (vendor) |
| `SWVERS` | object; `SWAPP` is the firmware, `a.b.c`, packed `a*10000+b*100+c`. The vendor driver refuses an ESATTO below 3.05.21 (30521) and accepts 10901-10998 (prototypes); this driver does the same |
| `LEDBLINKSTATUS` | contains `calrestart_` (any case) while the focuser needs calibration; the vendor driver refuses Connect then ("Focuser need calibration!"), and so does this one |
| `SN` | ESATTO serial number |
| `ARCO` | 1 when the ARCO port is enabled. INDI enables a disabled one and warns it must be calibrated; this driver writes nothing and refuses the rotator's Connect with a message instead |
| `ARCO_SN` | ARCO serial number (INDI) |
| `EXT_T` | external probe, degC as a string; `NC` with no probe, and the vendor driver treats below -120 as not connected |

## Focuser (`MOT1`)

| Key | Use |
| --- | --- |
| `ABS_POS_STEP` (get) | position in steps. INDI falls back to the older signed `ABS_POS` on firmware without it; the 3.05.21 floor makes that firmware a refused one, so the driver does not |
| `STATUS` (get) | object; `MST` the motor state, `stop` when idle (vendor compares upper-case). INDI: firmware 3.05.28 reports `BUSY` 0 while `MST` is still `dec`, braking for up to ~800 steps. Moving is `MST != stop` or `BUSY == 1` |
| `CAL_MAXPOS` (get) | travel in steps from the last calibration; the vendor driver uses it for `MaxStep` and `MaxIncrement` |
| `NTC_T` (get) | motor temperature, degC (a numeric string; INDI) |
| `GOTO` `n` (cmd) | absolute move: `{"req":{"cmd":{"MOT1":{"GOTO":12345}}}}`. The vendor driver sends it unclamped; ASCOM's clamp to `0..MaxStep` (#2028) is the driver's. INDI uses `MOVE_ABS {"STEP":n}` on the ESATTO and `GOTO` on the SESTO SENSO 3 |
| `MOT_STOP` (cmd) | stop |

Step size, microns per step (vendor table): `ESATTO2`, `ESATTO3`, `ESATTO4` 0.03417; `ESATTO35LP`
0.010547. Any other model, the 2" LP included, has none in the table (the vendor driver returns 0); this
driver throws `PropertyNotImplemented` for it, as AlpacaBridge does for an unknown step size.

Not sent: `CAL_STATUS` (calibration), `BKLASH`, `TCOMP`, `DIMLEDS`, `F_OUTW`/`F_INW`. INDI documents that
an aborted calibration leaves the zero position invalid (a move then ran 60 s against the inner end of an
ESATTO 2"; the 2" LP has an end sensor at its inner end only), so calibrating stays in PrimaLuceLab's
software. INDI starts a calibration two ways, both as the web interface does: `CAL_STATUS`
`ManageCalibInMinPosWithSensorAct` with the focuser fully in at its sensor, and, on an LP only, `CAL_STATUS`
`exec` away from the sensor, which moves in to the sensor and sets the zero position there (indilib/indi
a619f371f). The firmware keeps an aborted calibration running about 1 min at the sensor and about 2 min
with `exec` (e427f8305).

## Rotator (`MOT2`, INDI only)

| Key | Use |
| --- | --- |
| `POSITION_DEG` (get) | angle in the ARCO's own frame, -180..+180, positive counter-clockwise looking at the rotator from behind (INDI's comment on `MoveRotator`). The ARCO does not turn through +-180 |
| `STATUS` (get) | as `MOT1` |
| `MOVE_ABS` `{"DEG":d}` (cmd) | absolute move, `d` in -180..+180. The ARCO answers `{"res":{"cmd":{"MOT2":{"DEG":"done"}}}}`, without the `MOVE_ABS` level (fork rig, 2026-12-12, #3598) |
| `MOT_STOP` (cmd) | stop |

Not sent: `SYNC_POS` (INDI's Sync), `REVERSE` (INDI: "Do not use Primaluca native reverse since it has
some bugs"), `CAL_STATUS`. Sync is a driver-side offset in `config/rotator_sync_offsets.json` (decision
0008), so the ARCO's frame, and with it the travel limit, is never moved; Reverse mirrors the angle in the
driver, as INDI does.

Resolution: 1 arcsec per step (PrimaLuceLab ARCO 2" product page). INDI accepts an arrival within 0.01
deg and waits up to 3 s for a move that stopped further off to settle. INDI warns under 11 V on `VIN_12V`
that the ARCO cannot rotate reliably on USB power.

## Observed on an ESATTO 2" LP (fork rig, 2026-12-05)

- A move ends in two stages: the motor stops a few hundred steps short of the target (BUSY 0, MST "stop"),
  pauses for under 0.2 s, then makes a short final approach (216884, stopped, then 217418). The driver
  reads a stop short of the target as that pause for 1.5 s before it ends the move.
- One status exchange takes about 30 ms. The driver asks for ABS_POS_STEP and STATUS in one get where
  the unit answers both keys, and otherwise asks one key a request (unconfirmed which the ESATTO does).

## Observed on a SESTO SENSO 3 SC and an ESATTO 2" (fork rig, 2026-12-06)

- Both units sit behind a Silicon Labs CP2102N bridge whose USB descriptor names no PrimaLuceLab product; the
  model comes only from the JSON identity reply. The SESTO SENSO 3 SC identifies as `SESTOSENSO3SC`, firmware
  1.0.3; the SESTO SENSO 3 as `SESTOSENSO3`, firmware 1.0.9; the ESATTO 2" as `ESATTO2`, firmware 3.05.28.
- Without its 12 V supply the SESTO SENSO 3 SC answers a CAL_MAXPOS get with `"ERROR":"12V_PowerSupply_Error"`.
- The ESATTO 2" once sent a reply with its first 65 bytes missing, once left a status get unanswered during a
  move, and once stopped answering altogether until its 12 V was power-cycled. A get answered late by any unit
  can reach the driver after it has asked again; replies are matched to the request they answer.
