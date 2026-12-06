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

Nothing here is shared with the ESATTO/ARCO JSON framing: the ECCO2 speaks short `#XX!` text commands. Everything
marked **unconfirmed** waits for the rig (Robert's ECCO).

## What the module is

- A sensor box on a Vixen finder shoe: ambient temperature, humidity and pressure, plus up to three tube
  temperature probes (two in the box). Its ports are numbered 5, 6 and 7 to match the EAGLE's dew heater outputs.
- **It powers nothing.** With an EAGLE, EAGLE Manager drives the EAGLE's dew heater ports from the ECCO2's dew point
  and probe readings (plus a "Delta-T" margin). On a plain PC the manual says it monitors air temperature, humidity
  and pressure, and dew heater power cannot be controlled. No command in the vendor driver sets heater power.
- Behind an EAGLE, the vendor driver does not open the serial port: it reads the ECCO2 through EagleManager's local
  web service (`http://localhost:1380`, `getecco`, `getall`). That path is not described here.

## Link

- USB-C to the PC. The package ships FTDI's USB serial driver (`ftdibus`/`ftdiport`), so the bridge is an FTDI part
  (the exact chip and its USB IDs are **unconfirmed**).
- 9600 8N1, no handshake, read and write timeouts 1000 ms (the vendor driver's `SerialPort` settings).
- A request is the command plus CR. The reply is one line read up to CR, then trimmed; a trailing LF would be trimmed
  off the start of the next line, so CR or CRLF both work (which the unit sends is **unconfirmed**).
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
the key, then removes the key from it; a driver should match the key as a prefix). Example shape, **unconfirmed**:
`#ECCO2;FW2.0;Sn...;Ta2153;Ha4520;Pa101325;T1...;T2...;T3...;Ls1;St0`.

| Key | Meaning |
| --- | --- |
| `FW` | firmware: `1.0` or `2.0`. It picks the probe keys; any other value the vendor driver refuses as unsupported |
| `Sn` | serial number |
| `Ta` | ambient temperature, degC |
| `Ha` | relative humidity, % |
| `Pa` | pressure, hPa (the vendor UI's unit) |
| `T1` `T2` `T3` | probes 5, 6 and 7 with firmware `2.0` |
| `T5` `T6` `T7` | probes 5, 6 and 7 with firmware `1.0` |
| `Ls` | LED state, `1` on. The vendor reads it once, on the first packet, to set its dark-mode switch |
| `St` | probe status, below |

- **Number format**: temperatures, `Ha` and `Pa` are integers in hundredths; the vendor inserts the decimal point two
  characters from the end (`2153` is 21.53). How a value under 10 (fewer than three digits) or a negative one is sent
  is **unconfirmed**: the vendor code assumes at least two digits.
- **No reading**: `N.A.`, `--` or `---`.
- On the serial path every temperature is degC. The vendor's degF conversion applies only to EagleManager's data.
- **Dew point is not sent**: the vendor driver computes it on the PC from `Ta` and `Ha`. AlpacaBridge computes its
  own (Magnus formula), it does not copy the vendor's.
- Whether the packet ends with `!`, and which field is last, is **unconfirmed**. `St` is parsed as a plain integer,
  so a `!` stuck to it would break the vendor's status decoding.

## Probe status (`St`)

`St` is a decimal integer holding a 12-bit field (the vendor formats it as three hex digits and reads their bits).
Each probe gets one of three states:

| Probe | 0 "missing" if | else 2 "uncalibrated" if | else |
| --- | --- | --- | --- |
| 5 (`T1`/`T5`) | bit `0x020` set | bit `0x100` set | 1, OK |
| 6 (`T2`/`T6`) | bit `0x010` set | bit `0x080` set | 1, OK |
| 7 (`T3`/`T7`) | bit `0x008` set | bit `0x040` set | 1, OK |

The vendor UI paints state 0 red, 1 green and 2 orange, and shows a probe's temperature only in state 1 ("--"
otherwise). The manual says a probe with no data and an orange circle needs calibrating, hence the names; that 0
means "no probe plugged in" is **unconfirmed**. The other bits are unused by the vendor driver.

## What the vendor's ASCOM driver exposes

ObservingConditions: `Temperature` (`Ta`), `Humidity` (`Ha`), `Pressure` (`Pa`) and `DewPoint` (computed); the rest
are not implemented. `SkyQuality` comes from an EAGLE's EYE sensor, never from the ECCO2. The probe temperatures and
their states appear only in the vendor's own window, not over ASCOM.

## Not used

- The EAGLE / EagleManager path (web service on port 1380, `getecco`, `getall`, `getdarkmode`, `geteye`).
- Heater power: there is no command for it.

## Related

The ESATTO vendor driver (`ESATTO-ARCO-protocol.md`) strips the markers `#GS!`, `#GR!` and `#GW!` from its reply
lines. `#GW!` is the ECCO's read command, so an ECCO-style exchange may appear on the focuser link; why it does is
**unconfirmed**.
