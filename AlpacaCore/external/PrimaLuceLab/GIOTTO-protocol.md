# PrimaLuceLab GIOTTO serial protocol

What the `primalucelab` CoverCalibrator driver sends to a GIOTTO flat field panel (`primaluceCoverModel` `giotto`),
and where each fact comes from. PrimaLuceLab publishes no protocol document. Sources, neither copied, both read:

- **INDI** (primary): `drivers/auxiliary/giotto.cpp` and the `GIOTTO` class of
  `drivers/focuser/primalucacommandset.cpp` (LGPL-2.1+, master of 2026-12-06).
- **GIOTTO manual** 1.2 (PrimaLuceLab GIOTTO software package 1.4): the USB bridge, the 12 V supply, PLAY, the
  Wi-Fi Virtual HandPad and PrimaLuceLab's own ASCOM CoverCalibrator driver (not read).

The framing is the one the focuser uses (`ESATTO-ARCO-protocol.md`, "Framing"), on the same request handling
(`primalucelab_transport.cpp`). What the rig showed of the GIOTTO behind an ALTO-1 is in "Observed" at the end. What
is still marked **unconfirmed** was not seen on the rig.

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
| get `SN` | serial number, read for the description |
| get `MAX_BRIGHTNESS` | the top of the brightness range, ASCOM's `MaxBrightness`. INDI's handshake fails without it, and so does this driver's connect (a value below 1 too). The value is **unconfirmed**: the fake uses 255 until the rig run |
| get `BRIGHTNESS` | the level the panel holds, 0..`MAX_BRIGHTNESS`, lit or not |
| set `BRIGHTNESS` n | set the level. INDI checks for `"done"` |
| get `LIGHT` | 1 lit, 0 dark (INDI: `value == 1`) |
| set `LIGHT` 1 / 0 | light on or off. INDI writes it and reads no reply, so whether the unit answers `"done"` is **unconfirmed**; this driver takes no answer as no error and lets the next poll read the panel |

## The driver's use

- Connect reads `MODNAME`, `MAX_BRIGHTNESS`, `SWVERS` and `SN`, and writes nothing.
- The poll reads `LIGHT`, then `BRIGHTNESS`, every 500 ms (one request each: the two-key get the ALTO uses is for a
  node's keys).
- `CalibratorOn(b)`: set `BRIGHTNESS` b, then set `LIGHT` 1, so the panel never lights at the previous level.
  `CalibratorOff`: set `LIGHT` 0; the level is left as it is. Disconnect writes nothing (INDI's turns the light off).
- Whether a level change is instant or fades is **unconfirmed**: the driver reports no `NotReady` phase.

## Not used

- PLAY's DARK mode (the status LEDs) and the HandPad presets.
- The Wi-Fi link and its password.

## Observed on the GIOTTO behind an ALTO-1 (fork rig, 2026-12-07)

- The ALTO-1 shows up as a USB 2.0 hub (SMSC `0424:2514`) with two CP2102N bridges behind it: port 1 the ALTO, port
  2 the GIOTTO (`MODNAME` `GIOTTO`, firmware 1.03.09). Both ports exist without either 12 V cable plugged in.
- The GIOTTO answers a request it does not take with a bare `Error: ...` line, where the ALTO writes an `ERROR`
  member.
