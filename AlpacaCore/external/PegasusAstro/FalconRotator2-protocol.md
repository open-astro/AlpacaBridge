# Pegasus Astro Falcon Rotator v2 serial protocol

What the `pegasusastro` Rotator driver sends to a Falcon Rotator v2, and where each fact comes from. Written in this
repository; neither source is copied:

- **Vendor command list** (primary): <https://pegasusastro.com/command-list-for-falconv2/>, read 2026-12-30.
- **INDI**: `drivers/rotator/pegasus_falconv2.cpp`, for the timeouts and the two-decimal move angle.
- **Vendor manual**, for the cable limit.

"Measured on a unit" below has what a real unit showed; "Unconfirmed" has what is still open.

## Link

- A native USB port, manufacturer `PegasusAstro`, product `FalconRotator2`, `303a:9002`, 115200 8N1. `303a` is
  Espressif's vendor id, shared by every ESP32-S3 board, so the scan matches the product name.
- A command and its answer are one line each, ended by `\n`.

## Commands sent

| Command | Answer | Use |
|---|---|---|
| `F#` | `F2R_<serial>_<board revision>` | handshake |
| `FV` | `FV:<version>` | firmware version, optional |
| `FLIM` | `FLIM:0` or `FLIM:1` | cable limit on or off, read only, optional |
| `FA` | `F2R:position:is_running:speed:microsteps:direction` | state poll |
| `MD:<degrees>` | `MD:<degrees>` | turn to the unit's own angle |
| `FH` | `FH:1` | stop |

## Never sent

- `FN` (reverse), `SD` (sync), `FS` (speed) and `FLIM:n` change what the unit stores. How `FN` and `SD` act on the
  cable limit is not documented, so the driver keeps Reverse and Sync itself.
- `DR`, `TSOL` and `TSDR` (field derotation), `FF` (reboot) and the Wi-Fi commands are not used.

## Measured on a unit (firmware 2.1 and 2.3, direction flag 0)

- The angle grows clockwise seen from the camera side: `MD:80.00` from 170 turned it 90 degrees counterclockwise.
- It turns about 2.2 degrees a second, with a soft start and stop, and reports the exact target at rest.

## Cable limit

With the limit on, the unit turns at most 220 degrees one way from zero and reaches larger angles the other way
round. A short move can therefore take the long way and last minutes. An `FA` report shows it running throughout.

## Unconfirmed

- The answer to a refused `MD`: none is documented. The driver treats any answer but `MD:` as a move that may run.
- Whether an `MD` during a turn changes the target at once.
- How the reported angle changes when the unit's own direction flag is set.
