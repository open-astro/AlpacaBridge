# SVBONY SV241 Pro serial protocol

What a PC sends to the USB SV241 Pro power box, and where each fact comes from. SVBONY publishes no protocol
document. The source is issue #3349, which describes the frames of SVBONY's own ASCOM Switch driver for the SV241
with worked examples; nothing here is copied from that driver. Facts marked **rig** were read from Robert's SV241 Pro
on 2026-12-09 (firmware banner `SV241Pro` / `V1.3` / `2025-12-18`, through the rig Pi's `ch341` driver); everything
marked **unconfirmed** still waits for it.

## What the box is

- Five 12 V DC outputs (DC1..DC5), two USB groups (USB-C with USB1-2, and USB3-5), one adjustable regulated output
  (0..15.3 V), two dew heater PWM outputs, and sensors: input voltage, total power, ambient temperature and humidity
  (on the box), lens temperature (a probe).
- An ESP32 behind a WCH CH340 USB serial bridge (**rig**, 2026-12-09): `1a86:7523`, product "USB Serial", no USB
  serial number, bcdDevice `a2.33`, driver `ch341`; by-id `usb-1a86_USB_Serial-if00-port0`. It sits behind the box's
  own USB hub: a VIA VL817 (`2109:2817` USB 2, `2109:0817` USB 3, with a `2109:8817` Billboard device), then a
  Terminus `1a40:0101` hub, port 4. Everything plugged into the box's USB outputs hangs off the same hub, so unplugging
  the box's cable takes all of it off the host. Two CH340s without serial numbers share one by-id name (only one
  gets the link), so auto-detect also scans the raw `ttyUSB*` nodes and decides by probing.

## Link

- 115200 8N1, no handshake. Replies start within about 5 ms (**rig**).
- One request at a time. Request and reply are binary frames, never text.

### DTR, RTS and the restart (**rig**)

- While DTR and RTS are both high the ESP32 is held in reset; it boots when they drop. A boot prints the ESP32 ROM
  text (`ets Jun  8 2016 ...`, `rst:0x1 (POWERON_RESET)`, `load:`, `entry ...`), the firmware's NVS and SPIFFS lines,
  then the banner `SV241Pro`, `V1.3`, `2025-12-18` (CR LF each): 464 bytes, all within 3 s. Nothing else is sent
  unprompted.
- Linux's `ch341` raises both lines when the port is opened with a saved speed other than B0, and on any change from
  B0 to a real speed; it drops them on a change to B0. At B0 it keeps the CH340 at the last real rate it was given.
  So an open restarts the box unless the port's saved speed is B0, and dropping the lines right after the open (the
  first version of this driver) does not help: that drop is the restart. A port opened with B0 saved, and left at B0,
  talks at 115200 with both lines low and no restart.
- The driver therefore keeps the port at B0 for as long as it holds it, so the next open (its own, or a probe's) is
  quiet. When the saved speed is not B0 (a fresh plug-in, a Pi reboot, or another program used the port), the open
  has already raised the lines: the driver sets 115200, holds the lines 200 ms, drops them, parks at B0 and reads the
  boot text until the banner. That is one restart, logged as a warning. A quiet open that gets no answer (another
  program left B0 with the CH340 at another rate, or the box hung) gets one forced restart per Connect; an auto-detect
  probe never forces one.
- After the restart on the rig all seven switched outputs reported on (`01`) and PWM2 80. Whether that is a fixed
  power-on state or the last state restored from flash is **unconfirmed**.
- For a few seconds after a boot the sensors send placeholders: raw 0 for the input voltage and the power, raw 25600
  for the two temperatures and the humidity (2.0 degC, 2 %, 0.5 degC). Each sensor turned real on its own, some
  within 4 s, the ambient temperature after more than 6 s. After a restart the Connect waits for real values (at most
  about 15 s); mid-session, each sensor keeps its last real value while it sends a placeholder, for at most 15 s.
- On the rig the first Connect after a re-plug went through auto-detect: the probe's open restarted the box, and the
  Connect's quiet open 190 ms later read all placeholders. The probe now records its restart for that port; the
  Connect takes it, logs the warning, shows the banner and waits out the placeholders. A Connect also waits when a
  temperature or the humidity reads its placeholder with no restart it knows of (the 12 V input was cycled); a 0 V
  alone is served at once, since it is real while the 12 V input is off.
- This rests on how `ch341` treats B0; another serial driver, or a kernel that changes it, could restart the box on
  every Connect. The driver logs every restart it causes.

## Frames

A request is six bytes:

| Byte | Value |
|---|---|
| 0 | `24` (`$`) |
| 1 | `06` (the frame length) |
| 2 | the command |
| 3 | P1 |
| 4 | P2 |
| 5 | checksum |

The checksum is the sum of bytes 0..4 modulo 255. Issue #3349 reads SVBONY's driver as reducing only a sum above 255,
which keeps a sum of exactly 255 as `FF`; the box ignores such a request (**rig**, 2026-12-09: PWM2 to 203,
`24 06 01 09 CB FF`, was ignored and `24 06 01 09 CB 00` applied; ConformU found it). Worked examples from the issue: DC1 on is `24 06 01 00 FF 2B`; DC1 off is `24 06 01 00 00 2B` (FF and 00
give the same checksum); USB3-5 on is `24 06 01 06 FF 31`; the adjustable output to 15.3 V is `24 06 01 07 FD 30`;
the input voltage read is `24 06 03 00 00 2D`.

### Commands

| Cmd | Meaning | Reply |
|---|---|---|
| `01` | Set output P1 to P2 | none |
| `03` | Input voltage | value, raw / 100 V |
| `04` | Lens temperature | value, raw / 100 - 255.5 degC |
| `05` | Ambient temperature | value, raw / 100 - 254 degC |
| `06` | Ambient humidity | value, raw / 100 - 254 % |
| `07` | Power | value, see below |
| `08` | Output status | status |

There is no identity, model or firmware command: the driver identifies the box by a valid reply to `03`. The banner
a restart prints is shown in the device description when the driver saw one.

### Set (`01`)

- P1 0..6: DC1..DC5, USB-C with USB1-2, USB3-5. P2 `FF` is on, `00` off. The status reply reports on as `01`
  (**rig**).
- P1 7: the adjustable output, P2 = round(V x 253 / 15.3), 0..253 (12 V is `C6`).
- P1 8 and 9: the dew heaters labelled PWM1 and PWM2 on the box, P2 0..253. Issue #3349 calls them PWM2 and PWM3
  (the vendor driver's numbering); the rig confirmed channel 8 is the box's PWM1 (2026-12-09).
- The vendor driver also sends an "all on / all off" toggle (`FE` values); this driver never does.

The box sends no reply to a Set. The driver reads the outputs back with `08` and retries the read up to three times
before it reports the write as failed.

### Value replies (`03`..`07`)

Eight bytes: `24 08` (**rig**), the command echoed in byte 2, a big-endian signed 32-bit raw value in bytes 3..6, and
the checksum (the same rule as a request, over bytes 0..6) in byte 7. The vendor driver checks only the echo and the
checksum; this driver checks bytes 0 and 1 too. On the rig: `24 08 03 00 00 04 D3 07` is 12.35 V, the power read
raw 391 with nothing attached (1.02 W by the formula below).

Power: the vendor's formula is W = (15.57 x round(raw / 100 x V, 2) + 269.39) / 1000, with V the input voltage.
Whether it matches a known load is **unconfirmed**.

### Status reply (`08`)

Fourteen bytes: `24 0E` (**rig**), `08` in byte 2, bytes 3..9 the seven switched outputs (non-zero is on), byte 10 the
adjustable output's raw value, bytes 11 and 12 PWM1 and PWM2 (0..253), and the checksum in byte 13.

## Vendor driver defects the issue lists

- SetSwitch does nothing; GetSwitch always returns true.
- A DC write toggles against a cached state, so a cache that is out of date switches the wrong way. This driver
  sends the target value and reads it back.

## Unconfirmed on the rig

- Whether the outputs after a restart are a fixed power-on state or the last state restored.
- How long the sensors' start-up placeholders can last.
- What the lens temperature reads with the probe unplugged.
- The power formula against a known load.
- How soon after a Set the status reply shows it.
- Whether any request or firmware setting lets PWM1 take a value. On the rig (2026-12-09, firmware V1.3) PWM1 is the
  box's automatic dew heater (SVBONY's software shows it in auto and offers no manual mode, as far as Robert found)
  and applied no value at all: the status kept reporting 0 after `24 06 01 08 64 97` (PWM1 to 100), while PWM2
  (manual) took every value. The driver serves PWM1 read-only.
