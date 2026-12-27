# PrimaLuceLab GIOTTO serial protocol

What the `primalucelab` CoverCalibrator driver sends to a GIOTTO flat field panel (`primaluceCoverModel` `giotto`),
and where each fact comes from. PrimaLuceLab publishes no protocol document. Sources, neither copied, both read:

- **INDI** (primary): `drivers/auxiliary/giotto.cpp` and the `GIOTTO` class of
  `drivers/focuser/primalucacommandset.cpp` (LGPL-2.1+, master of 2026-12-06).
- **GIOTTO manual** 1.2 (PrimaLuceLab GIOTTO software package 1.4): the USB bridge, the 12 V supply, PLAY, the
  Wi-Fi Virtual HandPad and PrimaLuceLab's own ASCOM CoverCalibrator driver (not read).

The framing is the one the focuser uses (`ESATTO-ARCO-protocol.md`, "Framing"), on the same request handling
(`primalucelab_transport.cpp`). What the rig showed of each GIOTTO size (120, 150, 220, 255, 320) is in the "Observed"
sections at the end. What is still marked **unconfirmed** was not seen on the rig.

## Link

- The GIOTTO's USB-C port: a Silicon Labs CP2102N USB-UART bridge (manual: "Silicon Labs CP210x USB to UART
  Bridge"; the vendor package ships its driver), 115200 8N1 (INDI), no handshake.
- A GIOTTO plugged through an ALTO's USB and 12 V passthrough is still a USB serial device of its own, with its own
  port. The ALTO driver never talks to it, and this driver never talks to an ALTO.
- The CP210x is a common chip, so the scan probes every CP210x port with `MODNAME` and keeps the ones naming a
  GIOTTO.
- The panel also serves a Wi-Fi Virtual HandPad (its own network, `192.168.4.1`) and is driven by PLAY. Either can
  change the light while this driver is connected; the next poll reads the change.

## Unit (node-less)

Every GIOTTO key is unit-wide, under no node.

| Request | Use |
| --- | --- |
| get `MODNAME` | model: `GIOTTO` on the rig. INDI does not read it at its handshake; this driver refuses a unit whose `MODNAME` does not contain `GIOTTO` (case, spaces, `-` and `_` ignored) |
| get `SWVERS` | object; `SWAPP` is the firmware (`1.03.09` on the rig), read for the web UI. No firmware floor is known, so none is applied |
| get `SN` | serial number, read for the description: `GIOTTO`, the size, then the unit's serial (`GIOTTO15000362`, a GIOTTO 150, on the rig) |
| get `MAX_BRIGHTNESS` | the top of the brightness range, ASCOM's `MaxBrightness`. INDI's handshake fails without it, and so does this driver's connect (a value below 1 too). 114 on all five sizes on the rig: GIOTTO 120, 150, 220, 255 and 320 |
| get `BRIGHTNESS` | the level the panel holds, 0..`MAX_BRIGHTNESS`, lit or not. During a fade it already reads the new level |
| set `BRIGHTNESS` n | set the level; answers `"done"` (INDI checks for it) |
| get `LIGHT` | 1 lit, 0 dark (INDI: `value == 1`) |
| set `LIGHT` 1 / 0 | light on or off; answers `"done"` on the rig. INDI reads no reply, so this driver takes no answer as no error at once and lets the next poll check that the panel took the command |
| get `LIGHT_STATUS` | `off`, `fading` or `lighting` (rig); `on` on a GIOTTO 255 lit at power-up (`LIGHT_ATPWON` 1). This driver only tests for `fading`. Not read by INDI |
| get with several keys | one reply with every key asked: `{"LIGHT":"","BRIGHTNESS":""}` answers both (rig) |

## The driver's use

- Connect reads `MODNAME`, `MAX_BRIGHTNESS`, `SWVERS` and `SN`, and writes nothing.
- The poll reads `LIGHT` and `BRIGHTNESS` in one get (one request a key on a unit that does not answer it), then
  `LIGHT_STATUS`, every 500 ms. A unit whose first answer to `LIGHT_STATUS` is a refusal, a reply without the key
  or a value that is not text is read without it from then on, and no fade is reported for it. A `LIGHT_STATUS` get
  with no reply reads no fade for that frame, and the next frame asks again. After three first frames with no reply
  the unit is read without it too, so a unit that never answers costs at most three timeouts.
- `CalibratorOn(b)`: set `BRIGHTNESS` b, then set `LIGHT` 1, so the panel never lights at the previous level.
  `CalibratorOff`: set `LIGHT` 0; the level is left as it is. Disconnect writes nothing (INDI's turns the light off).
- A fade is `CalibratorState` `NotReady` and `CalibratorChanging` true: from `CalibratorOn` (before a poll has read
  it) until a poll reads `LIGHT_STATUS` other than `fading`, or for 5 s at most (a unit still fading past that is
  served `Ready`). A fade started outside the driver (PLAY, the HandPad) counts from the poll that first reads it.
  `CalibratorOff` is `Off` at once.

## Not used

- PLAY's DARK mode (the status LEDs) and the HandPad presets.
- The Wi-Fi link and its password.

## Observed on the GIOTTO 150 behind the ALTO-1 (fork rig, 2026-12-07)

- The ALTO-1 shows up as a USB 2.0 hub (SMSC `0424:2514`) with two CP2102N bridges behind it: port 1 the ALTO, port
  2 the GIOTTO (`MODNAME` `GIOTTO`, firmware 1.03.09). Both ports exist without either 12 V cable plugged in.
- The GIOTTO answers a request it does not take with a bare `Error: ...` line, where the ALTO writes an `ERROR`
  member.

## Observed on the GIOTTO 150 behind the ALTO-1 (fork rig, 2026-12-08)

Raw serial from the Pi, AlpacaBridge not holding the port; each light change approved by the owner.

- `SN` `GIOTTO15000362` (`MODNAME` stays `GIOTTO`; the size is in the serial number only). `MAX_BRIGHTNESS` 114,
  `SWVERS` `{"SWAPP":"1.03.09","SWWEB":"1.1"}`. USB: `10c4:ea60`, "Silicon Labs" / "CP2102N USB to UART Bridge
  Controller", no PrimaLuceLab string.
- An empty get (`{"req":{"get":""}}`) returns every key, among them `LIGHT_FADING` 1, `LIGHT_FADING_TIME` 10,
  `LIGHT_STATUS`, `VIN_12V`, `NTC_T`, `CUTOFF_TEMP`, `STRIPLIGHT_1`/`_2` calibration and the Wi-Fi access point's
  settings. This driver reads none of the others.
- Off to on at 10 (set `BRIGHTNESS` 10, then set `LIGHT` 1): both answer `"done"` in about 40 ms. The first read
  after it is `LIGHT` 1, `BRIGHTNESS` 10, `LIGHT_STATUS` `fading`; 0.5 s later `lighting`.
- 10 to 60 while lit, read every 0.1 s: `BRIGHTNESS` reads 60 at once, `LIGHT_STATUS` `fading` for about 0.55 s,
  then `lighting`. The owner saw the panel brighten smoothly.
- `LIGHT` 0: `"done"`, `LIGHT_STATUS` `off` at the first read (no fade), and `BRIGHTNESS` keeps 60.
- This driver, ConformU 4.6.0 over localhost (run approved by the owner): 0 errors, 0 issues, 0 timing issues.
  `CalibratorOn` at 0, 28, 56 and 85 reached `Ready` after 0.6 s, at 114 after 1.1 s; `CalibratorOff` was `Ready` at
  once. Report: `AlpacaCore/conformu/PrimaLuceLab/GIOTTO 150/Linux-arm64.txt`.

## Observed on a GIOTTO 120 in the 150's place (fork rig, 2026-12-08)

- `SN` `GIOTTO1200158`: one character shorter than the 150's `GIOTTO15000362`, so the serial after the size has no
  fixed width. This driver only shows `SN` in the description and never splits it.
- `MODNAME` `GIOTTO`, `SWVERS` `{"SWAPP":"1.03.09","SWWEB":"1.1"}`, `MAX_BRIGHTNESS` 114, `LIGHT_FADING` 1 with
  `LIGHT_FADING_TIME` 10, and the same key set in an empty get as the 150. USB: CP2102N `10c4:ea60`, as on the 150.
- ConformU 4.6.0, this driver over localhost (run approved by the owner): 0 errors, 0 issues, 0 timing issues.
  `CalibratorOn` reached `Ready` after 0.6 s at 0, 28 and 56 and 1.1 s at 85 and 114 (ConformU polls the state about
  every 0.5 s); `CalibratorOff` was `Ready` at once. Report: `AlpacaCore/conformu/PrimaLuceLab/GIOTTO 120/Linux-arm64.txt`.

## Observed on a GIOTTO 255 behind the ALTO-2 (fork rig, 2026-12-08)

- `SN` `GIOTTO25500120`, `MODNAME` `GIOTTO`, `SWVERS` `{"SWAPP":"1.03.09","SWWEB":"1.1"}`, `MAX_BRIGHTNESS` 114,
  `LIGHT_FADING` 1 with `LIGHT_FADING_TIME` 10, `NUM_STRIPLIGHTS` 1, and the same key set in an empty get as the 120.
  USB: CP2102N `10c4:ea60` on port 2 of the ALTO-2's hub, the ALTO-2 on port 1.
- `LIGHT_ATPWON` 1: after its 12 V was switched on the panel read `LIGHT` 1, `BRIGHTNESS` 0 and `LIGHT_STATUS` `on`, a
  value the 120 and 150 never showed (they read `lighting` once lit). This driver tests only for `fading`, so the
  panel was served lit at 0, `Ready`.
- ConformU 4.6.0, this driver over localhost (run approved by the owner), starting from that state: 0 errors, 0
  issues, 0 timing issues. `CalibratorOn` reached `Ready` after 0.6 s at 0, 28 and 56 and 1.1 s at 85 and 114;
  `CalibratorOff` was `Ready` at once and left `LIGHT_STATUS` `off`. Report:
  `AlpacaCore/conformu/PrimaLuceLab/GIOTTO 255/Linux-arm64.txt`.

## Observed on a GIOTTO 220 (fork rig, 2026-12-09)

- `SN` `GIOTTO2200029`, `MODNAME` `GIOTTO`, `SWVERS` `{"SWAPP":"1.03.09","SWWEB":"1.1"}`, `MAX_BRIGHTNESS` 114,
  `LIGHT_FADING` 1 with `LIGHT_FADING_TIME` 10, `NUM_STRIPLIGHTS` 1, `LIGHT_ATPWON` 0, and the same 44 keys in an
  empty get as the 120. USB: CP2102N `10c4:ea60`, serial `f0ee3cfaa56aeb118275242eb44045d7`. Before the run: `LIGHT` 0, `BRIGHTNESS` 0,
  `LIGHT_STATUS` `off`, `VIN_12V` 12.55, `NTC_T` 30.6 °C.
- ConformU 4.6.0, this driver over localhost (run approved by the owner): 0 errors, 0 issues, 0 timing issues.
  `CalibratorOn` reached `Ready` after 0.6 s at 0, 28 and 56 and 1.1 s at 85 and 114; `CalibratorOff` was `Ready` at once. Report:
  `AlpacaCore/conformu/PrimaLuceLab/GIOTTO 220/Linux-arm64.txt`.

## Observed on a GIOTTO 320 (fork rig, 2026-12-09)

- `SN` `GIOTTO32000112`, `MODNAME` `GIOTTO`, `SWVERS` `{"SWAPP":"1.03.09","SWWEB":"1.1"}`, `MAX_BRIGHTNESS` 114,
  `LIGHT_FADING` 1 with `LIGHT_FADING_TIME` 10, `NUM_STRIPLIGHTS` 1, `LIGHT_ATPWON` 0, and the same 44 keys in an
  empty get as the 120. USB: CP2102N `10c4:ea60`, serial `4447e5ce678bee11937005028acbdcd8`. Before the run: `LIGHT` 0, `BRIGHTNESS` 114,
  `LIGHT_STATUS` `off`, `VIN_12V` 13.00, `NTC_T` 19.1 °C.
- ConformU 4.6.0, this driver over localhost (run approved by the owner): 0 errors, 0 issues, 0 timing issues.
  `CalibratorOn` reached `Ready` after 0.6 s at 0, 28, 56 and 85 and 1.1 s at 114; `CalibratorOff` was `Ready` at once. Report:
  `AlpacaCore/conformu/PrimaLuceLab/GIOTTO 320/Linux-arm64.txt`.
