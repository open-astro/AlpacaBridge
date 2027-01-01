---
applyTo: "AlpacaCore/src/vendors/alnitak/**,AlpacaCore/include/alpacacore/vendor/alnitak/**,AlpacaCore/tests/*alnitak*,AlpacaCore/conformu/Alnitak/**"
---

### Alnitak

Devices: CoverCalibrator (flat panels and dust covers that speak Optec's Alnitak generic commands: the DIY
ArduinoFlatBox, and by the same command list Optec's Flip-Flat, Flat-Man, Flat-Man L/XL and Remote Dust Cover).

Protocol: [Alnitak generic commands](../../AlpacaCore/external/Alnitak/Alnitak-generic-commands.md). **No device has been
tested**, only the simulated panel (`AlpacaCore/conformu/Alnitak/Fake/`): the boot time, the USB descriptors and the
cover's travel time are not measured. An ArduinoFlatBox run would
cover that model only.

- The product id in every reply says what the device has: 10, 15 and 19 a light only, 98 a cover only, 99 both. The
  missing half reads `NotPresent`, and its methods throw `MethodNotImplemented` after the connection check. Any other id
  refuses the connect.
- The unused places of a reply are the letter `O` from Optec and the ArduinoFlatBox, and zeros elsewhere. Only the
  replies to `S`, `J`, `B` and `V` are read for digits.
- `ReadSpec::skip` is `"\r"`. With the default `"\r\n"` the LF that ends a reply is skipped, and every read times out.
- **The port stays open across a Disconnect.** An open restarts an Uno, and a restarted ArduinoFlatBox reports its
  cover closed wherever it is ([Arduino-class
  rule](driver-lifecycle.instructions.md#arduino-class-serial-devices-reset-when-the-port-opens-qhycfw3)). The wrapper's
  `disconnect()` ends the session and keeps a healthy port; `release_port()`, a lost link, a refused connect, another port
  and the destructor close it. The session flag, not the descriptor, refuses a command that a Disconnect overtook.
- A refused handshake closes the port before it throws: `util::serial_endpoint_stale()` would take the driver's own claim
  for another device's and scan again, which restarts boards.
- **Requests are filled with zeros, never with the letter `O` of Optec's list.** The ArduinoFlatBox takes the second byte
  of a line as the command and does not check the first, so a `>POOO` that lost its first bytes to the boot reads as Open
  and drives the cover. INDI sends zeros too.
- The handshake asks `>P000` for 4 s on a connect (ConformU allows 5 s) and 2.5 s on a probe, because the board may be
  booting. Every second line is `000000>P000`: a board that holds the end of a cut line misreads every 6-byte request
  after it, and only a longer line uses that up. Keep both; zeros alone leave such a board unable to connect.
- RTS is dropped after the open and DTR stays up: a Leonardo sends nothing with both low.
- The driver never moves the cover by itself. It logs a WARN when a connect opened the port and the cover reads closed,
  because it cannot tell a closed cover from a restarted board. The web form asks the user to close the cover first.
- Auto-detect probes genuine Arduino boards only (`alnitak_usb_tokens()`). A CH340 clone or an Optec unit needs its
  port named: their USB chips are shared with mounts and power boxes that an open can restart. The vendor ids match the
  descriptor only, because a serial number in a by-id name can contain the same digits.

Served state per getter ([decision 0010](../../docs/decisions/0010-snapshot-served-state.md) rule 6), from a
`util::PolledState` (`>S000`, and `>J000` with a light, every 500 ms). A frame is stale after 1 s; stale alone never
refuses. Three failed polls latch a fault; a fault that stands for `util::kLinkStalenessBound`, or a pulled cable at
once, loses the link ([decision 0009](../../docs/decisions/0009-link-loss-and-relink-policy.md)). A lost link throws
`NotConnected` from every getter.

- `CoverState`: `Moving` from the command until a poll asked after it shows the cover still at the wanted end. A poll
  3 s or more after the command that finds the motor at rest anywhere else (status 3 included) makes it `Error`, and so
  do 90 s without an end; both stay until the next cover command or connect. With no commanded move, status 3 reads
  `Error` while the device reports it. A fault reads `Unknown`.
- `CoverMoving`: true exactly while `CoverState` is `Moving`. A failed move and a fault throw `DriverException`.
- `CalibratorState`: `Ready` while the device reports its light on, else `Off`. A fault reads `Unknown`.
- `CalibratorChanging`: false; a fault throws `DriverException`.
- `Brightness`: the device's level while the light is on, else 0. A fault throws `DriverException`.
- `CalibratorOn` sends the level before `>L000`, so the panel never lights at the level it remembers. Level 0 still turns
  the light on, so the device itself reports Ready at zero.
- A cover command with no reply throws and still records the move: the cover may be moving, and the poll finds out.
- `HaltCover` throws `MethodNotImplemented`: there is no stop command
  ([decision 0030](../../docs/decisions/0030-cover-move-truth.md)).
