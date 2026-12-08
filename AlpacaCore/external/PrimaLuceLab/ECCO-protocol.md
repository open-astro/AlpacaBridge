# PrimaLuceLab ECCO2 serial protocol

What a PC sends to an ECCO2 environmental module on its own USB port, and where each fact comes from. PrimaLuceLab
publishes no protocol document, and INDI has no ECCO driver (neither `indilib/indi` nor `indi-3rdparty`, checked
2026-12-07). Sources, neither copied, both read:

- **Vendor driver** (primary): PrimaLuceLab "PLL ASCOM ObservingConditions v3.2" (ECCO2 software package 3.2,
  installer of 2024-04-11), local server `ASCOM.ObCo_srv.exe` (class `SharedResources`, form `frmMaterial`) and
  `ASCOM.ObCo_srv.ObservingConditions.dll`, read from the IL. The installer is Inno Setup 6.1; as with the ESATTO
  package (`ESATTO-ARCO-protocol.md`), the single `zlb\x1a` chunk (offset 859648) is raw LZMA1 and each .exe/.dll
  carries Inno's x86 call filter, which has to be undone before the .NET metadata parses.
- **ECCO2 manual** (EN, version 1.2, in the same package): what the module is, how it connects, the EAGLE
  relationship, calibration and dark mode.
- **Rig** (2026-12-07): one `#GW!` to Robert's ECCO2 (firmware 2.0, all three probe ports reading, on Windows as an FTDI
  "USB Serial Port"), reply captured byte for byte. Nothing else was sent. Marked **rig** below.

Nothing here is shared with the ESATTO/ARCO JSON framing: the ECCO2 speaks short `#XX!` text commands. Everything
marked **unconfirmed** waits for more time on the rig.

## What the module is

- A sensor box on a Vixen finder shoe: ambient temperature, humidity and pressure, plus up to three tube
  temperature probes (two in the box). Its ports are numbered 5, 6 and 7 to match the EAGLE's dew heater outputs.
- **It powers nothing.** With an EAGLE, EAGLE Manager drives the EAGLE's dew heater ports from the ECCO2's dew point
  and probe readings (plus a "Delta-T" margin). On a plain PC the manual says it monitors air temperature, humidity
  and pressure, and dew heater power cannot be controlled. No command in the vendor driver sets heater power.
- Behind an EAGLE, the vendor driver does not open the serial port: it reads the ECCO2 through EagleManager's local
  web service (`http://localhost:1380`, `getecco`, `getall`). That path is not described here.

## Link

- USB-C to the PC through an FTDI FT-X bridge, USB ID `0403:6015` (**rig**; the package ships FTDI's driver). On
  Linux that is `ftdi_sio`, a `ttyUSB*` node. The rig carries a second, unrelated `0403:6015` device, so the USB ID
  alone never decides.
- 9600 8N1, no handshake, read and write timeouts 1000 ms (the vendor driver's `SerialPort` settings).
- A request is the command plus CR. The reply is one line ending `!` then CRLF (**rig**). The vendor reads up to CR and
  trims, so the LF is left over and trimmed off the next reply; a driver should read to LF (or either terminator)
  and drop empty lines.
- One request at a time: the vendor driver refuses a second request while one is waiting for its reply.
- The vendor driver caches a read for 500 ms.
- FTDI bridges are common, so a port scan has to probe: a `#GW!` whose reply's first field contains `#ECCO`.

## Commands

| Request | Reply | Use |
| --- | --- | --- |
| `#GW!` | one `;`-separated packet, below | read everything |
| `#CA!` | `#CAOK!` on success | calibrate the probes. The manual: probes must hang free in the air, all at the same temperature, while calibrating |
| `#SL;n!` | not checked | status LED off (`n` 0) or on (`n` 1). The vendor's "Dark Mode" sends 0 |

The vendor driver writes nothing at connect: it opens the port and sends `#GW!`.

## The `#GW!` packet

Fields are split on `;`. The first field must contain `#ECCO`: `#ECCO2` marks an ECCO2, anything else containing
`#ECCO` an earlier model. Every other field is found by its key (the vendor matches the first field that *contains*
the key, then removes the key from it and trims). The **rig** reply, serial number elided, CRLF not shown:

`#ECCO2;FW 2.0;Ls 1;Sn ECCO2....;St 0;Ta 2212;Ha 3951;Pa 97226;T1 2115;T2 2236;T3 2203; ER 0000 0000 0000!`

- A space separates each key from its value, and the last field starts with one: a driver should trim each field,
  then match the key as a prefix followed by a space.
- The order on the rig is `FW`, `Ls`, `Sn`, `St`, `Ta`, `Ha`, `Pa`, `T1`..`T3`, `ER`. Find fields by key, not position.
- The `!` is stuck to the last field (`ER`), not to `St`. Strip a trailing `!` before parsing.

| Key | Meaning |
| --- | --- |
| `FW` | firmware: `1.0` or `2.0`. It picks the probe keys; any other value the vendor driver refuses as unsupported |
| `Sn` | serial number |
| `Ta` | ambient temperature, degC |
| `Ha` | relative humidity, % |
| `Pa` | pressure, hPa (the vendor UI's unit) |
| `T1` `T2` `T3` | probes with firmware `2.0`: `T1` is port 7, `T3` port 5 (**rig** and EagleManager; the vendor ASCOM driver's code reads them the other way round, see Probe status) |
| `T5` `T6` `T7` | probes 5, 6 and 7 with firmware `1.0` |
| `Ls` | LED state, `1` on. The vendor reads it once, on the first packet, to set its dark-mode switch |
| `St` | probe status, below |
| `ER` | `St` again, as twelve binary digits in three groups of four, most significant first (**rig**: `St 72` came with `ER 0000 0100 1000`, `St 0` with all zeros). Not read by the vendor driver; at most a cross-check |

- **Number format**: temperatures, `Ha` and `Pa` are integers in hundredths; the vendor inserts the decimal point two
  characters from the end. On the rig `Ta 2212` is 22.12 degC, `Ha 3951` 39.51 %, and `Pa 97226` 972.26 hPa, the
  station pressure (not reduced to sea level), which is what ASCOM's `Pressure` asks for. A driver should divide the
  integer by 100 rather than insert a point. How a value under 10 (fewer than three digits) or a negative one is
  sent is **unconfirmed**: the vendor code assumes at least two digits.
- The firmware `2.0` unit sends `T1`..`T3`, the keys the vendor code expects (**rig**), but not in its port order.
- **No reading**: the vendor code treats `N.A.`, `--` or `---` as none, but a probe unplugged from its port still
  sends a number (**rig**: with port 7 unplugged every `T` key still had a value). Whether a probe reading is real
  is decided by `St` alone.
- On the serial path every temperature is degC. The vendor's degF conversion applies only to EagleManager's data.
- **Dew point is not sent**: the vendor driver computes it on the PC from `Ta` and `Ha`. AlpacaBridge computes its
  own (Magnus formula), it does not copy the vendor's.

## Probe status (`St`)

`St` is a decimal integer holding a 12-bit field (the vendor formats it as three hex digits and reads their bits).
Each probe gets one of three states:

| Port | Key, firmware `2.0` (**rig**) | 0 "missing" if | else 2 "uncalibrated" if | else |
| --- | --- | --- | --- | --- |
| 5 | `T3` | bit `0x020` set | bit `0x100` set | 1, OK |
| 6 | `T2` (by elimination) | bit `0x010` set | bit `0x080` set | 1, OK |
| 7 | `T1` | bit `0x008` set | bit `0x040` set | 1, OK |

Bits and keys both follow the port labels on the box, and PrimaLuceLab's EagleManager shows them the same way
(**rig** screenshot with the port 5 probe unplugged: 5 red with no value, 6 at 23.4 degC = `T2`, 7 at 22.8 degC =
`T1`). Only the vendor ASCOM driver's code differs: it stores `T1` as its port 5 temperature and `T3` as port 7.
Whether that driver's own window then shows the two swapped was not tried. AlpacaBridge maps by the rig. With firmware `1.0`
the vendor code reads `T5`..`T7` as ports 5..7; that is **unconfirmed** (no such unit here).

The vendor UI paints state 0 red, 1 green and 2 orange, and shows a probe's temperature only in state 1 ("--"
otherwise). The manual says a probe with no data and an orange circle needs calibrating, hence the names. The other
bits are unused by the vendor driver.

On the **rig**:

- All three probes plugged in: `St 0`, every probe OK.
- The probe on the port labelled 7 unplugged: `St 72` (`0x048`), the two bits the vendor code gives port 7,
  "missing" `0x008` and "uncalibrated" `0x040`. "Missing" wins, so that port reads state 0. Seen twice, before and
  after a reboot of the PC.
- Plugged back in: `St 0` again at the next `#GW!`, with no `#CA!` sent. Unplugging a probe does not cost its
  calibration.
- The unplugged probe still had a temperature: a driver must hide a probe reading unless its state is OK, as the
  vendor UI does.
- With port 7 out, `T1` moved (21.15 to 23.45 degC, then 22.79 to 25.05 degC, back to 22.76 on replug) and `T3`
  barely changed.
- The probe on the port labelled 5 unplugged: `St 288` (`0x120`), port 5's "missing" `0x020` and "uncalibrated"
  `0x100`. This time `T3` moved (25.49 to 25.81 degC, back to 25.53 on replug) and `T1` held at 22.77. Plugged back
  in: `St 0`.
- Port 6 unplugged (driver run on Linux, 2026-12-07): the driver's `eccoprobes` showed port 6 `missing` from the next
  poll and `ok` (22.87 degC) again after the replug, ports 5 and 7 `ok` throughout, so port 6's missing bit `0x010` is
  confirmed. `T2` is its key by elimination (the action hides a missing probe's number).

### Driver run on Linux (rig, 2026-12-07)

The driver (`ecco_rig_check`, a read-only harness over `create_primalucelab_ecco_by_index`) on a Raspberry Pi,
Debian 13 arm64, with the ECCO2 moved from the Windows rig:

- **USB on Linux**: `0403:6015`, by-id `usb-FTDI_FT230X_Basic_UART_<serial>-if00-port0`, node `/dev/ttyUSB0`. The
  scan's `FTDI` and `FT230X` tokens match the by-id name; auto-detect found the module and connected in 256-464 ms.
- **Identity**: model `ECCO2`, firmware `2.0`, serial `ECCO21196`.
- **Cable pulled**: the next poll's read failed with `EIO` (errno 5) and the driver lost the link at once: `Connected`
  false, every member `NotConnected` with the reason, port released.
- **Ta after quick reads**: the first packet of a connect read `Ta` 20.88 and 20.89 in two runs against a steady
  23.34-23.35 on the polls before and after, with `Ha` unchanged, and one `Refresh` sent shortly after a poll read
  22.12. Each followed another `#GW!` within a few hundred milliseconds (the scan's probe, then the handshake).
- **Spacing measured** (a script sending `#GW!` at set gaps, same day): after a 5 s pause `Ta` read 23.68; a `#GW!`
  0.1 s later read 22.45, a second one 0.1 s after that 21.22. Each quick read takes 1.23 degC off, and the steps add
  up. Gaps of 0.3 s and 0.5 s alternated between low and correct readings; 1 s, 2 s and 5 s read 23.68 every time.
  `Ha`, `Pa` and the probes were unaffected. So the module wants about 1 s between reads; the vendor driver's 500 ms
  cache does not cover it.
- **With the 1.5 s read spacing** (fc514a4f6, same day): the connect waited 1.5 s after the auto-detect probe
  (connected in 1633 ms) and its first reading, `Ta` 23.39, matched every poll after it over 15 s; a `Refresh` 2.1 s
  after the last poll read again and also gave 23.39.

## What the vendor's ASCOM driver exposes

ObservingConditions: `Temperature` (`Ta`), `Humidity` (`Ha`), `Pressure` (`Pa`) and `DewPoint` (computed); the rest
are not implemented. `SkyQuality` comes from an EAGLE's EYE sensor, never from the ECCO2. The probe temperatures and
their states appear only in the vendor's own window, not over ASCOM.

## What the driver does

`primalucelab_ecco_driver.cpp`, an ObservingConditions device (interface 2) under the catalog vendor `primalucelab`,
with the `#GW!` exchange in `primalucelab_ecco_protocol_wrapper.cpp`:

- **Reads only.** `#GW!` is the one command it sends: at connect (three attempts, 1 s each), every 2 s from the
  poll, and on `Refresh`.
- **Read spacing**: no `#GW!` within 1.5 s of the last one, answered or not. A `Refresh` or a poll that comes sooner
  keeps the last reading and sends nothing; each connect read waits out 1.5 s after any `#GW!` on the same port (an
  auto-detect probe, the previous connection's last poll, or the connect's own unanswered try, whose reply may only have
  been lost). `#CA!` and `#SL` are never sent; calibration and the LED stay in PrimaLuceLab's software.
- **Sensors**: `Temperature` (`Ta`), `Humidity` (`Ha`), `Pressure` (`Pa`, station pressure as sent, not reduced to
  sea level) and `DewPoint`, computed from `Ta` and `Ha` with the Magnus formula (a = 17.62, b = 243.12), as the
  vendor driver computes one. The rest answer `PropertyNotImplemented`. `AveragePeriod` is 0 only. A value sent as
  `N.A.`, `--` or `---`, longer than six digits (line noise; the widest real field, `Pa`, has five), or out of its
  range (temperatures -50 to +85 degC, `Ha` 0 to 105 %, `Pa` 300 to 1100 hPa; the manual rates the module for -20 to
  +60 degC and gives no sensor ranges) reads `DriverException`. `Ha` over 100 up to 105 % (a capacitive sensor near
  saturation) reads 100 %. A probe value out of range is `null` in `eccoprobes`. The rest of the packet still reads. An `St` longer than six digits trusts no probe.
- **Probes**: the Action `eccoprobes` returns the three probe ports from the last packet as
  `{"probes":[{"port":5,"state":"ok","temperature":22.03},...]}`, `state` one of `ok`, `missing`, `uncalibrated`
  from `St` (missing wins). The temperature is `null` unless the probe is `ok`, because an unplugged probe still sends
  a number. The keys the packet carries pick the mapping, not the `FW` string. A packet with `T1`..`T3` (firmware 2.0)
  reads port 5 from `T3` and port 7 from `T1` (rig), and port 6 from `T2` (by elimination). A packet without them reads
  `T5`..`T7` as ports 5..7 (firmware 1.0 per the vendor driver; **unconfirmed** on a unit).
- **Link loss** (decision 0009): three failed polls latch a fault (`Connected` true, readings `DriverException`), a
  fault standing past 30 s or a hangup is a lost link (`Connected` false, port released) until the client connects
  again.
- **Auto-detect**: FTDI and PrimaLuceLab-named by-id links and raw `ttyUSB*`/`ttyACM*` nodes with an FTDI or
  PrimaLuceLab descriptor, each probed with `#GW!` under the owner name `PrimaLuceLab ECCO`. `primaluceIndex` counts
  ECCO modules only. On Linux the module's by-id name carries `FTDI` and `FT230X` (rig Pi, 2026-12-07); a module whose
FTDI chip has been renamed by PrimaLuceLab is **unconfirmed**.

## Not used

- The EAGLE / EagleManager path (web service on port 1380, `getecco`, `getall`, `getdarkmode`, `geteye`).
- Heater power: there is no command for it.

## Related

The ESATTO vendor driver (`ESATTO-ARCO-protocol.md`) strips the markers `#GS!`, `#GR!` and `#GW!` from its reply
lines. `#GW!` is the ECCO's read command, so an ECCO-style exchange may appear on the focuser link; why it does is
**unconfirmed**.
