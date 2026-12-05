---
applyTo: "AlpacaCore/src/vendors/deepskydad/**,AlpacaCore/include/alpacacore/vendor/deepskydad/**,AlpacaCore/tests/*deepskydad*,AlpacaCore/conformu/DeepSkyDad/**"
---

### Deep Sky Dad

Devices: CoverCalibrator (FP1 and FP2 flat panels: a motorized flap with an LED panel).

Protocol: from INDI's `drivers/auxiliary/deepskydad_fp.cpp` (not confirmed against the vendor's Windows ASCOM
driver). Validated on an FP2 with ConformU 4.6.0 on a Raspberry Pi (Debian 13 arm64): 0 errors, 0 issues, 0 timing
issues (`AlpacaCore/conformu/DeepSkyDad/FP2/Linux-arm64.txt`); the FP1 path is not run on hardware. The panel is a native USB CDC port (`/dev/ttyACM*`) at a fixed
115200 8N1. Commands are `[XXXX...]` and every reply is framed `(...)`; the wrapper reads to the `)`.
`[GFRM]` returns the firmware banner (FP2 names `DeepSkyDad.FP2`, the model test INDI uses), `[GMOV]` the motor
running flag, `[GLON]` the light, `[GOPS]` the FP2 flap (0 closed, 1 open, anything else part-way) or `[GPOS]` the FP1
flap angle (270 closed, 0 open), `[GLBR]`/`[SLBRnnnn]` the brightness (0..4096), `[SLON0|1]` the light, and
`[STRG0]`/`[STRG270]` then `[SMOV]` the flap target and move, each answered `(OK)`.

- Cover, light and brightness are served from a `util::PolledState` (four exchanges every 500 ms); a getter never
  touches the port. Commands run on the caller under `command_mutex_` (an I/O-level lock, before `mutex_`), each a
  short exchange: `[SMOV]` answers at once and the move is followed by the poll.
- Served state per getter ([decision 0010](../../docs/decisions/0010-snapshot-served-state.md) rule 6). A frame is
  stale once it is older than 1 s (two poll periods); stale alone never refuses. Three failed polls in a row latch a
  fault; the next good poll clears it. A fault that stands for `util::kLinkStalenessBound`, or a pulled cable at
  once, loses the link ([decision 0009](../../docs/decisions/0009-link-loss-and-relink-policy.md)).
  - `CoverState` (and `CoverMoving`, which is `CoverState == Moving`): a stale frame is served as the last flap
    reading. During a commanded move only a frame measured after the command can end it, so a stale frame keeps
    `Moving` (the 90 s bound still applies). A latched fault reads `Unknown`; a lost link throws `NotConnected`.
  - `CalibratorState`: served from the frame's `[GLON]`: `Ready` while the panel is lit, otherwise `Off`, except
    after `CalibratorOn(0)` (see below). A stale frame is served as the last light reading. A latched fault reads
    `Unknown`; a lost link throws `NotConnected`.
  - `Brightness`: the frame's `[GLBR]` while `[GLON]` says lit, otherwise 0. A stale frame is served as the last
    reading. A latched fault throws `DriverException` (a number cannot say "unknown", issue #237); a lost link
    throws `NotConnected`.
  - `CalibratorOn`/`CalibratorOff` write the light through to the frame, so a read right after the command sees it
    before the next poll. A light switched outside the driver (the vendor's app, a panel that lost power) is served
    from the next poll, within 500 ms; nothing is seeded at connect, the first frame is the state.
- CoverState after Open/Close: `Moving` until a poll measured after the command shows the motor stopped at the wanted
  end. A stop elsewhere after the 3 s start grace, or a move still running after 90 s, is a failed move and reads
  `Error` until the next cover command or a reconnect (the ASCOM async FAQ). The FP2 flap takes 11 s each way on
  hardware, so the 90 s bound leaves a wide margin.
- `HaltCover` sends nothing: INDI documents no stop command, so, as the Gemini Rev2 and WandererCover drivers do, it
  stops reporting the move; CoverState then reads the panel's own end, or `Unknown` part-way.
- `CalibratorOn(0)` is `Ready` at zero brightness and sends `[SLON0]` (the panel is dark) rather than an `[SLBR0000]`
  the firmware may refuse. A dark frame cannot say Ready, so the driver keeps `calibrator_ready_at_zero_` under
  `mutex_`: set by `CalibratorOn(0)`, cleared by any other `CalibratorOn`, `CalibratorOff` and a connect. While it is
  set a dark panel reads `Ready` at 0, also after the panel was lit and darkened outside the driver. Brightness reads
  0 while the calibrator is Off.
- The Name is `Deep Sky Dad Flat Panel` until a `[GFRM]` reply names the model, then `Deep Sky Dad FP2` or
  `Deep Sky Dad FP1` ([decision 0024](../../docs/decisions/0024-device-names.md) rule 1); the model stays known after a
  disconnect.
- Auto-detect only probes ports whose USB descriptor names Deep Sky Dad (`deepskydad_flatpanel_usb_tokens()`); the
  panel's VID:PID is unconfirmed, so the web form recommends an explicit port.
- The heater (`[GHTT]`, `[GHTM]`, `[SHTMn]`) is not exposed: CoverCalibrator has no member for it.
- Start ConformU with the flap closed. With the flap open at the start, ConformU 4.5.3 runs `CloseCover`, then
  `HaltCover` before it has classified the cover as asynchronous, and reports a spurious HaltCover issue; from a
  closed flap the order is Open, Close, Halt and the run is clean.
