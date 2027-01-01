# Alnitak generic commands (flat panels and dust covers)

What the `alnitak` CoverCalibrator driver sends, and where each fact comes from. Written in this repository; no source
is copied:

- **Optec, "Alnitak Generic Commands", Rev 44, 6/12/2017** (primary): the command list for the Flip-Flat, Flat-Man,
  Flat-Man L, Flat-Man XL and the Flip-Mask/Remote Dust Cover.
- **ArduinoFlatBox** (<https://github.com/ivonnyssen/ArduinoFlatBox>, sketch last changed in `8af089ee`): a DIY panel's sketch that
  speaks the same commands. Read for its timing and its limits.
- **INDI**: `drivers/auxiliary/flip_flat.cpp`, as a cross-check.

Nothing here is confirmed on hardware yet.

## Link

9600 baud, 8 data bits, no parity, 1 stop bit, RTS negated.

A request is 6 bytes: `>`, a letter, three characters, CR. A reply is 8 bytes: `*`, the same letter, a two-digit
product id, three characters, LF. Where a command has no value, Optec's list prints the letter `O` in those
places, in requests and replies. INDI sends zeros and expects zeros back. The driver sends zeros, because a cut request
full of `O` is an Open command to the ArduinoFlatBox, and it does not check those places in a reply. That Optec's own
products accept zeros rests on INDI's use of them, not on a test here.

| Product id | Product | Cover | Light |
|---|---|---|---|
| 10 | Flat-Man XL | no | yes |
| 15 | Flat-Man L | no | yes |
| 19 | Flat-Man | no | yes |
| 98 | Flip-Mask / Remote Dust Cover | yes | no |
| 99 | Flip-Flat; the ArduinoFlatBox default | yes | yes |

The ArduinoFlatBox sketch names 10 and 15 the other way round. Both are lights only, so only the Name could differ.

## Commands

| Request | Reply | Use |
|---|---|---|
| `>P000` | `*PiiOOO` | find the device |
| `>V000` | `*Viivvv` | firmware version |
| `>S000` | `*Siiqrs` | status |
| `>O000` / `>C000` | `*OiiOOO` / `*CiiOOO` | open / close the cover |
| `>L000` / `>D000` | `*LiiOOO` / `*DiiOOO` | light on / off |
| `>Bxxx` | `*Biixxx` | set the brightness, 000 to 255 |
| `>J000` | `*Jiixxx` | read the brightness |

Status: `q` is 1 while the motor runs; `r` is 1 while the light is on; `s` is 0 for a cover at neither end, 1 closed,
2 open, 3 timed out. There is no command to stop the cover.

## ArduinoFlatBox behaviour (from its sketch)

- It waits for 6 bytes, reads to the CR, takes the second byte as the command without checking that the first is `>`,
  and then drops everything else that has arrived. A second command sent early is lost. Bytes another program left in
  the buffer join the next command, which is then not understood.
- A line cut short by the boot leaves its end in the buffer. Each later 6-byte request then completes that end and
  leaves its own end behind, so none is understood until a longer line arrives.
- The cover turns at 1 rpm, 2038 steps to a turn: about 15 s for 90 degrees.
- It has no position sensor. Whenever the board starts, it assumes that **the cover is closed** and the light is off.
  With the cover really open, Close then does nothing and Open drives it another 90 degrees.
- Opening the port restarts an Uno, a Nano and most clones. Boards with native USB, such as the Leonardo, do not
  restart, and send nothing unless DTR is raised.
- The light is on pin 13, which has no PWM on an Uno: below half brightness it is then off, and above it fully on. The
  sketch says to use a PWM pin.
- `>V` answers 003.

## Unconfirmed

- How long a board takes to answer after its port opens. The driver keeps asking for 4 s.
- Whether clearing HUPCL prevents the restart on the next open. It did not on a QHYCFW3, so the driver keeps the port
  open instead.
- What an Optec product answers to a command for a part it does not have, and which USB descriptor each one shows.
