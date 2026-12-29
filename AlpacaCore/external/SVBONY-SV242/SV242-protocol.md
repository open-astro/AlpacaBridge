# SVBONY SV242 focuser (EAF) serial protocol

Source: the behaviour of SVBONY's Windows ASCOM driver 1.3.0 (`Svbony_EAF_Setup1.30.exe`), written up in our own words.
SVBONY publishes no protocol document. **Nothing here has been confirmed on hardware yet**; the open points are at the
end.

## Link

USB serial, 115200 baud, 8N1, no flow control. The vendor driver leaves DTR and RTS low.

## Frame

Requests and replies have the same shape:

| Byte | Meaning |
| --- | --- |
| 0 | `21` |
| 1 | `AB` |
| 2 | whole frame length, 5 to 64 |
| 3 | command; a reply repeats the request's, or is `EE` for an error |
| 4.. | data, 0 or more bytes |
| last | checksum: the sum of every earlier byte, modulo 256 |

Integers are 32-bit big-endian. The firmware version request is `21 AB 05 0A DB`.

## Commands

| Code | Name | Request data | Reply data |
| --- | --- | --- | --- |
| `01` | read position | | int32 |
| `02` | set position (no motion) | int32 | byte, 0 = failed |
| `03` / `04` | read / set jog step | / int32 | int32 / |
| `05` / `06` | jog forward / backward by the jog step | | |
| `07` / `08` | read / set speed | / int32 | int32 / |
| `09` | read temperature | | uint32: `raw / 100 - 255` degC; `FFFFFFFF` = no reading |
| `0A` | read firmware version | | major, minor, patch |
| `0B` | stop | | |
| `0C` | move to a position | int32 | byte, 0 = refused (outside the travel) |
| `0D` | make the current position zero | | |
| `0E` | read state | | byte: 0 idle, 1 moving, 2 fault |
| `0F` | read configuration | | position, max position, jog step, speed (int32 each), state, reverse, temperature present (a byte each) |
| `10` / `11` | enable / disable the motor | | |
| `12` / `13` | set / read reverse | byte / | / byte |
| `14` | read "is moving" | | byte, 1 = moving |
| `15` | read diagnostics | | fault register, diagnostic register, flags: bit 0 stall, 1 over-current, 2 over-temperature, 3 driver chip answers, 4 stall detection on |
| `16` | set stall detection | byte | byte, 1 = done |
| `17` / `18` | read / set backlash | / int32 | int32 / |
| `19` / `1A` | read / set silent mode | / byte | byte / byte, 1 = done |
| `1B` | reset the Wi-Fi access point | | byte, 1 = done |
| `1C` | set max position, 1 to 999999 (firmware 2.3.0 or later) | int32 | byte, 1 = done |
| `1D` / `1E` | read / set motor warming while idle | / byte | byte / byte, 1 = done |

AlpacaBridge sends only `09`, `0A`, `0B`, `0C`, `0F`, `14` and `15`. It never changes a stored setting.

## To confirm on hardware

- The USB bridge chip and its descriptor (auto-detect filters on it).
- Whether raising DTR and RTS restarts the focuser, and how long a restart takes.
- That `14` and the state byte of `0F` agree, and how soon after `0C` they show motion.
- Whether every command is answered during a move, whether Stop (`0B`) is answered at all, and when the `0C` reply comes.
- The checksum rule. The SV241's is modulo 255, and the version request has the same checksum under both.
- What the temperature reads just after a start; the SV241 sends placeholders for some seconds.
- That a motor fault shows as state 2, and what clears it.
- Whether the Wi-Fi link carries the same frames, and on which port.
