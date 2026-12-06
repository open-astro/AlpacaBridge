---
applyTo: "AlpacaCore/src/vendors/primalucelab/**,AlpacaCore/include/alpacacore/vendor/primalucelab/**,AlpacaCore/tests/*primalucelab*,AlpacaCore/conformu/PrimaLuceLab/**,AlpacaCore/external/PrimaLuceLab/**"
---

### PrimaLuceLab

Devices: Focuser (ESATTO, SESTO SENSO 3) and Rotator (the ARCO, plugged into the focuser's rotator port). One unit,
two ASCOM devices, `primalucelab_focuser_driver.cpp` (`MOT1`) and `primalucelab_rotator_driver.cpp` (`MOT2`), over
ONE serial session (`primalucelab_protocol_wrapper.cpp`), the iOptron iFR shape ([iOptron](ioptron.instructions.md),
"iFR focuser-rotator"). The ARCO has no USB port of its own: it is reached only through the focuser it is plugged
into. Catalog vendor `primalucelab`, both devices with the same three fields (`connectionType`, `portPath`,
`primaluceIndex`).

Protocol summary, sources and what is unconfirmed: `AlpacaCore/external/PrimaLuceLab/ESATTO-ARCO-protocol.md`.
The focuser side comes from PrimaLuceLab's own ASCOM driver 3.7 (read from the IL) cross-checked with INDI; the ARCO
side from INDI `esattoarco.cpp` only. Not yet validated on hardware: the rig is an ESATTO 2" LP with an ARCO 2", and
a SESTO SENSO 3.

- **Framing**: one compact JSON request rooted at `req` plus CRLF; one reply line, CR- or LF-terminated, read with
  `util::read_until` (terminators `\r\n`, `skip` cleared, empty lines skipped). The vendor driver strips `#GS!`,
  `#GR!` and `#GW!` anywhere in a reply line; INDI skips lines starting `ERR:` and treats `Error:` as a refusal. The
  link does all three. AlpacaCore carries no JSON library: `primalucelab_json.{h,cpp}` is a small private reader for
  the replies, never used outside the vendor. Some readings are JSON strings (`NTC_T`, `EXT_T`): read them with
  `Value::as_number()`, which takes a number or a numeric string.
- **Answers to `set`/`cmd`**: a `done` anywhere under `res.<verb>.<node>` is accepted, an `ERROR` there or an
  `Error:` reply refused, anything else `Silent`. A Silent `GOTO` or `MOVE_ABS` is not an error: the move is watched
  through the status frame (where the `done` of a nested command sits is unconfirmed on the rig).
- **Connect checks, the vendor driver's**: `MODNAME` names the family (`ESATTO*`, `*SENSO3`; anything else, a SESTO
  SENSO 2 or a GIOTTO included, is refused); `SWVERS.SWAPP` below 3.05.21 (ESATTO) or 1.00.00 (SESTO SENSO 3) is
  refused, packed `a*10000+b*100+c`, with 10901..10998 accepted as prototypes; `LEDBLINKSTATUS` containing
  `calrestart_` is refused ("needs calibration"). The focuser also refuses a `CAL_MAXPOS` of 0. Every refusal names
  what to do in PrimaLuceLab's software. Nothing is written to the unit at connect.
- **Focuser**: `MaxStep` and `MaxIncrement` are `CAL_MAXPOS`. Moves are `GOTO` (the vendor driver's command, not
  INDI's `MOVE_ABS`), clamped to `0..MaxStep` by the driver (#2028). Moving is `BUSY == 1 or MST != "stop"`: INDI saw
  an ESATTO (3.05.28) report `BUSY` 0 while `MST` was still `dec`, braking for up to ~800 steps, and a SESTO SENSO 3
  the same in encoder-feedback transitions. `StepSize` comes from the vendor driver's table (ESATTO 2/3/4 0.03417,
  ESATTO 3.5" LP 0.010547 microns) and is `PropertyNotImplemented` for any other model, the 2" LP and the SESTO SENSO
  3 included (the vendor driver answers 0). `Temperature` is the external probe (`EXT_T`, `NC` or below -120 is none),
  else the motor's `NTC_T`, cached 2 s. Calibration, backlash, temperature compensation and the LED dimmer are never
  sent.
- **ARCO**: the refusal for a disabled ARCO port (`ARCO` 0) is the rotator's; INDI enables it, this driver does not.
  `POSITION_DEG` is the ARCO's own frame, -180..+180, positive counter-clockwise from behind; `MechanicalPosition` is
  it wrapped to 0..360. **The ARCO's frame is never moved**: `SYNC_POS` is not sent (Sync is a decision 0008 offset
  in `config/rotator_sync_offsets.json`, so the travel limit the frame defines stays where PrimaLuceLab's calibration
  put it), and neither is `REVERSE` (INDI: the native reverse "has some bugs"); Reverse mirrors the angle in the
  driver and is kept across a reconnect, not a restart. A move is sent as the frame angle inside -180..+180, so it
  never turns through the stop. `StepSize` is 1 arcsec (the product page).
- **ARCO moves**: IsMoving is held for 2 s after `MOVE_ABS` until a frame shows the motor running or at the target
  (INDI's start grace), and a move that stops more than 0.01 deg off target reads moving for up to 3 s more while it
  settles (INDI's settle window); past that the driver logs how far off it stopped and reports it stopped.
- **Auto-detect**: the ESATTO's USB-UART bridge is a Silicon Labs CP210x (the vendor package ships its driver); the
  scan takes CP210x and PrimaLuceLab-named by-id links and raw `ttyUSB*`/`ttyACM*` nodes and probes each with
  `MODNAME` under the owner name `PrimaLuceLab`. A CP210x is common, so only the `MODNAME` decides. The second
  device of a unit finds the port held by its sibling and keeps it at its index without probing (decision 0017
  rule 3), so the focuser and the ARCO of one unit both take `primaluceIndex` 0. The SESTO SENSO 3's USB bridge is
  unconfirmed.
- **Fake**: `tests/fake_primalucelab.h` advances a moving motor on the driver's first read of each frame (the
  focuser's `ABS_POS_STEP`, the ARCO's `POSITION_DEG`), so the position and `STATUS` of one frame agree, as on a
  unit. Knobs reproduce the markers, `ERR:` lines, braking, a delayed start and an ARCO that stops short.
- **Test executables**: the driver, link and JSON cases (`test_primalucelab_focuser.cpp`, `_rotator.cpp`, `_link.cpp`,
  `_json.cpp`) build into their own `alpacacore_primalucelab_tests`, which links only `alpacacore` and
  `alpacacore_primalucelab`. In `alpacacore_tests` they pushed the all-vendors coverage build past the +/-128 MiB reach
  of an arm64 direct call (`relocation truncated to fit: R_AARCH64_CALL26`). The `[stress]` registration and the
  builtin-catalog case (`test_primalucelab_catalog.cpp`) stay in `alpacacore_tests`: the TSan job runs
  `alpacacore_tests "[stress]"`, and the catalog case needs `alpacacore_builtins`. Run the moved cases with
  `AlpacaHTTP/build/AlpacaCore/tests/alpacacore_primalucelab_tests`; ctest runs both.
