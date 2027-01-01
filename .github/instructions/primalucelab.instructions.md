---
applyTo: "AlpacaCore/src/vendors/primalucelab/**,AlpacaCore/include/alpacacore/vendor/primalucelab/**,AlpacaCore/tests/*primalucelab*,AlpacaCore/conformu/PrimaLuceLab/**,AlpacaCore/external/PrimaLuceLab/**"
---

### PrimaLuceLab

Devices: Focuser (ESATTO, SESTO SENSO 3), Rotator (the ARCO, plugged into the focuser's rotator port) and
ObservingConditions (the ECCO2 environmental module, on its own USB port; last bullet). One unit,
two ASCOM devices, `primalucelab_focuser_driver.cpp` (`MOT1`) and `primalucelab_rotator_driver.cpp` (`MOT2`), over
ONE serial session (`primalucelab_protocol_wrapper.cpp`), the iOptron iFR shape ([iOptron](ioptron.instructions.md),
"iFR focuser-rotator"). The ARCO has no USB port of its own: it is reached only through the focuser it is plugged
into. Catalog vendor `primalucelab`, both devices with the same three fields (`connectionType`, `portPath`,
`primaluceIndex`, 0 to INT_MAX). `PrimaLuceLink::acquire()` goes through a
`util::SharedLinkRegistry` (#3922), as the iFR does: a unit in its handshake never holds up a Connect on another port,
and a Connect that arrives while the last holder is still closing the port waits for that close. The session is request/response with no poll, so an idle pull
fails no exchange: since #3481 `link_alive()` also asks the link's `note_unplugged()` (the node gone, no I/O), and
`Connected` reads false at once for both devices with the port released when the I/O lock is free.

Two more devices are CoverCalibrators, each on its own USB port and its own link: the ALTO telescope cover motor
(`primalucelab_alto_driver.cpp`, `primalucelab_alto_link.cpp`) and the GIOTTO flat field panel
(`primalucelab_giotto_driver.cpp`, `primalucelab_giotto_link.cpp`). They share the one (`primalucelab`,
`covercalibrator`) catalog entry, which adds a fourth field, `primaluceCoverModel` (`alto`, the default, or
`giotto`), to the same three; `primaluceIndex` counts units of the chosen model. See "ALTO" and "GIOTTO" below.

Protocol summary, sources and what is unconfirmed: `AlpacaCore/external/PrimaLuceLab/ESATTO-ARCO-protocol.md`.
The focuser side comes from PrimaLuceLab's own ASCOM driver 3.7 (read from the IL) cross-checked with INDI; the ARCO
side from INDI `esattoarco.cpp` only. Validated on hardware with ConformU 4.6.0-rc.1 (Raspberry Pi, Debian 13 arm64),
0 errors and 0 issues each: ESATTO 2" LP and ESATTO 2" (firmware 3.05.28), SESTO SENSO 3 (1.0.9), SESTO SENSO 3 SC
(1.0.3) and ARCO 2 on the ESATTO 2" LP (`AlpacaCore/conformu/PrimaLuceLab/`). Not run on hardware: the ESATTO 3",
4" and 3.5" LP, and an ARCO on a SESTO SENSO 3.

- **Framing**: one compact JSON request rooted at `req` plus CRLF; one reply line, CR- or LF-terminated, read with
  `util::read_until` (terminators `\r\n`, `skip` cleared, empty lines skipped). The vendor driver strips `#GS!`,
  `#GR!` and `#GW!` anywhere in a reply line; INDI skips lines starting `ERR:` and treats `Error:` as a refusal. The
  link does all three. AlpacaCore carries no JSON library: `primalucelab_json.{h,cpp}` is a small private reader for
  the replies, never used outside the vendor. Some readings are JSON strings (`NTC_T`, `EXT_T`): read them with
  `Value::as_number()`, which takes a number or a numeric string.
- **Answers to `set`/`cmd`**: a `done` anywhere under `res.<verb>.<node>` is accepted, an `ERROR` there or above, or an
  `Error:` reply refused, any other reply line `Unclear`, and no reply within 1 s `Silent`. A line of the same verb that
  names another key is skipped as a late answer (#3598); when nothing better comes within the 1 s, it makes the result
  `Unclear`. A Silent or Unclear `GOTO` or `MOVE_ABS` is not an error: the move is watched through the status frame
  (where the `done` of a nested command sits is unconfirmed on the rig).
  A write that the port did not take is not `Silent`: the command throws `NotWritten` (a `DriverException`), and a move
  puts back the motion it was to replace, as for a refusal (#3922). The ALTO's `HaltCover` counts it as a failed try.
- **Connect checks, the vendor driver's**: `MODNAME` names the family (`ESATTO*`, `*SENSO3`; anything else, a SESTO
  SENSO 2 or a GIOTTO included, is refused); `SWVERS.SWAPP` below 3.05.21 (ESATTO) or 1.00.00 (SESTO SENSO 3) is
  refused, packed `a*10000+b*100+c`, with 10901..10998 accepted as prototypes; `LEDBLINKSTATUS` containing
  `calrestart_` is refused ("needs calibration"). The focuser also refuses a `CAL_MAXPOS` of 0. Every refusal names
  what to do in PrimaLuceLab's software. Nothing is written to the unit at connect.
- **One initiator at a time, and Halt cancels** (#3922, the iFR rotator's shape, #3913): `initiator_mutex_` is held over
  a whole `move()` of the focuser, and over a whole Sync, a Reverse change and the read and send of every move of the
  ARCO. Lock order: `transition_mutex_`, `initiator_mutex_`, a status cache, the session's I/O lock, `mutex_`. Halt,
  the getters and `set_connected()` never take it. A Halt or a Disconnect cancels a move that was not sent yet:
  `motion_generation_` is read when the move is called (before the 250 ms quiet wait) and checked under the I/O lock
  right before `GOTO` and right before each `MOVE_ABS`, and the move fails with `InvalidOperation` (`NotConnected`
  while disconnected); the client must send it again. A move the unit refuses puts back the motion it was to replace,
  so an earlier move is still watched for a miss.
- **Focuser**: `MaxStep` and `MaxIncrement` are `CAL_MAXPOS`. Moves are `GOTO` (the vendor driver's command),
  clamped to `0..MaxStep` by the driver (#2028). A unit that refuses `GOTO` gets INDI's `MOVE_ABS {"STEP":n}` once,
  and `MOVE_ABS` for the rest of the session when it takes it (`PrimaLuceLink::focuser_goto()`). Moving is `BUSY == 1 or MST != "stop"`: INDI saw
  an ESATTO (3.05.28) report `BUSY` 0 while `MST` was still `dec`, braking for up to ~800 steps, and a SESTO SENSO 3
  the same in encoder-feedback transitions. `StepSize` comes from the vendor driver's table (ESATTO 2/3/4 0.03417,
  ESATTO 3.5" LP 0.010547 microns) and is `PropertyNotImplemented` for any other model, the 2" LP and the SESTO SENSO
  3 included (the vendor driver answers 0). `Temperature` is the external probe (`EXT_T`, `NC` or below -120 is none),
  else the motor's `NTC_T`, cached 2 s. Calibration, backlash, temperature compensation and the LED dimmer are never
  sent. A move that follows an arrival the driver saw goes out no sooner than 250 ms after it: a SESTO SENSO 3 SC
  ran a `GOTO` sent 14 ms after arriving at its final-approach creep speed (#3600).
  **After `MOT_STOP` an ESATTO (3.05.28) keeps every position key stale** (`ABS_POS_STEP`, `POSITION_STEP`, alone or
  with `STATUS`): off the real stop by up to 6713 steps on an ESATTO 2, and on the start value after a short move.
  One get of `ABS_POS` once the motor reads stopped makes all of them read the real stop (fork rig 2026-12-19, #3599;
  an `ABS_POS` read while `MST` is still `dec` left `ABS_POS_STEP` one `CAL_BKLASH` short). So after a Halt of a move
  the first stopped frame sends that get (its value unused: on a SESTO SENSO 3 `ABS_POS` is in encoder units), and
  IsMoving stays true until stopped frames show one position for 500 ms (5 s at most). `Position` is `POSITION_STEP`;
  the SESTO SENSO 3 and SC report the same in both keys.
  A move that stops more than 10 steps from its target (`kMissSteps`; 0.34 microns on an ESATTO), or never starts, is a
  failed move once the 1.5 s settle window ends: IsMoving raises `DriverException` until the next Move, Halt or
  reconnect (#3913). A smaller miss is logged only. How close a good move lands is not measured on a rig.
- **ARCO**: the refusal for a disabled ARCO port (`ARCO` 0) is the rotator's; INDI enables it, this driver does not.
  `POSITION_DEG` is the ARCO's own frame, -180..+180, positive counter-clockwise from behind; `MechanicalPosition` is
  it wrapped to 0..360. **The ARCO's frame is never moved**: `SYNC_POS` is not sent (Sync is a decision 0008 offset
  in `config/rotator_sync_offsets.json`, so the travel limit the frame defines stays where PrimaLuceLab's calibration
  put it), and neither is `REVERSE` (INDI: the native reverse "has some bugs"); Reverse mirrors the angle in the
  driver, `MechanicalPosition` included
  ([ascom-contract](ascom-contract.instructions.md#rotator-reverse-and-mechanicalposition-all-rotator-drivers)),
  and is kept across a reconnect, not a restart. A move is sent as the frame angle inside -180..+180, so it
  never turns through the stop. `StepSize` is 1 arcsec (the product page).
- **ARCO moves**: the ARCO answers `MOVE_ABS {"DEG":d}` with `{"MOT2":{"DEG":"done"}}`, one level short of the
  request; the transport's late-reply filter takes a reply that leaves out a level as this request's (#3598). IsMoving is held for 2 s after `MOVE_ABS` until a frame shows the motor running or at the target
  (INDI's start grace), and a move that stops more than 0.01 deg off target reads moving for up to 3 s more while it
  settles (INDI's settle window); past that, or when the motor never started, the move has failed and IsMoving raises
  `DriverException` until the next move, Halt or reconnect (#3913). The arrival is judged in the ARCO's own frame, against
  the angle that was sent, so a Sync, a Reverse change or a `TargetPosition` write during a move does not make it miss.
  Halt keeps `TargetPosition` (the halted move's target) and opens no settle window.
- **Auto-detect**: the ESATTO's USB-UART bridge is a Silicon Labs CP210x (the vendor package ships its driver); the
  scan takes CP210x and PrimaLuceLab-named by-id links and raw `ttyUSB*`/`ttyACM*` nodes and probes each with
  `MODNAME` under the owner name `PrimaLuceLab`. A CP210x is common, so only the `MODNAME` decides. The second
  device of a unit finds the port held by its sibling and keeps it at its index without probing (decision 0017
  rule 3), so the focuser and the ARCO of one unit both take `primaluceIndex` 0. The SESTO SENSO 3's USB bridge is
  unconfirmed.
- **Fake**: `tests/fake_primalucelab.h` advances a moving motor on the driver's first read of each frame (the
  focuser's `POSITION_STEP`, the ARCO's `POSITION_DEG`), so the position and `STATUS` of one frame agree, as on a
  unit. Knobs reproduce the markers, `ERR:` lines, braking, a delayed start, an ARCO that stops short and an ESATTO
  whose first stopped frame after `MOT_STOP` is stale (`set_halt_stale()`).
- **Test executables**: the driver, link and JSON cases (`test_primalucelab_focuser.cpp`, `_rotator.cpp`, `_link.cpp`,
  `_json.cpp`, `_units.cpp`) build into their own `alpacacore_primalucelab_tests`, which links only `alpacacore` and
  `alpacacore_primalucelab`. In `alpacacore_tests` they pushed the all-vendors coverage build past the +/-128 MiB reach
  of an arm64 direct call (`relocation truncated to fit: R_AARCH64_CALL26`). The `[stress]` registration and the
  builtin-catalog case (`test_primalucelab_catalog.cpp`) stay in `alpacacore_tests`: the TSan job runs
  `alpacacore_tests "[stress]"`, and the catalog case needs `alpacacore_builtins`. Run the moved cases with
  `AlpacaHTTP/build/AlpacaCore/tests/alpacacore_primalucelab_tests`; ctest runs both.
- **ECCO2** (`primalucelab_ecco_driver.cpp`, its wire in `primalucelab_ecco_protocol_wrapper.cpp`): an ObservingConditions device on the module's own USB port (FTDI FT-X,
  9600 8N1), not part of the focuser's session: its own `SerialLink` under the owner name `PrimaLuceLab ECCO`, so a
  focuser scan and an ECCO scan skip each other's ports. Same three catalog fields; `primaluceIndex` counts ECCO
  modules. Protocol and rig evidence: `AlpacaCore/external/PrimaLuceLab/ECCO-protocol.md`. The driver sends `#GW!`
  only: **never `#CA!` (calibrate) or `#SL` (LED) without asking Robert first**, and the fake records any other
  request so a test can assert none went out. Keep reads 1.5 s apart (`kEccoMinReadSpacing`): a `#GW!` within about
  1 s of the last one reads `Ta` 1.23 degC low per quick read (rig); `set_quick_read_error()` makes the fake do the
  same. On one link the driver spaces reads on the task clock from its last `#GW!`, answered or not; the wait
  before each handshake read of a new link (after a probe, a Disconnect or an unanswered try) and the reply deadline are wire time, on the steady
  clock in the wrapper (decision 0005 rule 6). On firmware 2.0 port 5 is `T3` and port 7 is `T1` (rig; the vendor
  driver's code reads them the other way round), port 6 `T2` by elimination; the keys the packet carries pick the mapping,
  not the `FW` string, and a packet without `T1`..`T3` reads `T5`..`T7` (firmware 1.0, unconfirmed). An unplugged probe still sends a temperature, so the `eccoprobes` action serves `null` for any
  probe whose `St` bits are not clear. Fake: `tests/fake_primalucelab_ecco.h`; cases: `test_primalucelab_ecco.cpp`
  (in `alpacacore_primalucelab_tests`).
- **Request handling** (`primalucelab_transport.{h,cpp}`, private): the framing, the marker and `ERR:` handling, the
  400 ms get retry, the two-key status get, and the command answers, shared by the focuser
  session, the ALTO link and the GIOTTO link. Each user passes its own names (owner, device, noun), so every error
  and log line names the device it is about. A change there is a change to every device: run every test file.
- **Unit link and holder** (`primalucelab_unit.{h,cpp}`, private, ALTO and GIOTTO only): `UnitLink` is the port, the
  connect handshake (three `MODNAME` tries, the device's model check, a mandatory read when it has one, then `SWVERS` and `SN`), and the
  link's health; `UnitHolder` is the driver half: resolve and connect, the identity, the 500 ms poll (`PolledState`),
  the fault and loss answers, and the loss stamp. Both are members, not bases (decision 0013 section 5). Each driver
  keeps its own commands, `set_connected()`, teardown and lock order, and declares the holder last, so the poll joins
  first. The focuser and the ARCO share a session with other checks and stay on `PrimaLuceSessionHolder`. The fakes
  share `tests/fake_primalucelab_unit.h`; the cases both devices must pass are in `test_primalucelab_units.cpp`, run
  once over each, so a change here is tested on both.
- **Serial scans** use `primalucelab_scan.h` for the focuser, ALTO, GIOTTO and ECCO. Each supplies its own
  probe and owner. A connected sibling carries an empty model and retains its position.
- **ALTO** (`primalucelab_alto_{link,driver}.cpp`): protocol summary, sources and what is unconfirmed in
  `AlpacaCore/external/PrimaLuceLab/ALTO-protocol.md` (INDI `alto.cpp` and the ALTO manual; no vendor driver read).
  A CoverCalibrator with a cover and no calibrator: the calibrator members check the connection, then answer
  `PropertyNotImplemented` / `MethodNotImplemented`, and `CalibratorState` is `NotPresent` (the Gemini Flat Panel
  Lite's shape). A GIOTTO panel plugged through the ALTO's passthrough is a separate USB serial device with its own
  port and its own driver, never reached through the ALTO. Open is `set MOT1 POSITION 100`, close 0, halt
  `MOT_STOP`; the cover is Open or Closed at 100 or 0 with the motor still, Unknown part-way, and a move that stops
  short after a 3 s start grace, or runs past 120 s, is Error until the next command (the Deep Sky Dad shape).
  `CAL_ALTO` is never sent, and nothing is written at connect. The ALTO link claims its port under its own owner name
  `PrimaLuceLab ALTO` (decision 0017 rule 4): the focuser scan skips a connected ALTO's port instead of counting it as
  its sibling, and the ALTO scan counts it without a probe. A `MODNAME` without `ALTO` is refused. Fake:
  `tests/fake_primalucelab_alto.h` (moves advance on the `POSITION` read, or run until `finish_move()`); cases in
  `test_primalucelab_alto.cpp` (the shared ones in `test_primalucelab_units.cpp`), in `alpacacore_primalucelab_tests`.
  - Served state per getter ([decision 0010](../../docs/decisions/0010-snapshot-served-state.md) rule 6). The poll
    reads `MOT1` `POSITION` and `STATUS` every 500 ms, and a frame is stale once it is older than 1 s (two poll
    periods); stale alone never refuses. Three failed polls in a row latch a fault; the next good poll clears it. A
    fault that stands for `util::kLinkStalenessBound`, or a port gone at once, loses the link, and its loss time is
    stamped once and consumed by the next Connect
    ([decision 0009](../../docs/decisions/0009-link-loss-and-relink-policy.md) rule 3).
  - `CoverState`: a stale frame is served as the last motor reading. During a commanded move only a frame measured
    after the command can end it, so a stale frame keeps `Moving` (the 120 s bound still applies). A latched fault
    reads `Unknown`; a lost link throws `NotConnected`.
  - `CoverMoving`: true exactly while `CoverState` is `Moving`. A failed move and a latched fault throw
    `DriverException`; a lost link `NotConnected`.
  - `HaltCover` ([decision 0030](../../docs/decisions/0030-cover-move-truth.md)): sent on a faulted link too; a `MOT_STOP` with
    no answer, or one that the port did not take, is sent up to three times, then throws `DriverException` with the
    move still reported; a refusal throws at once. An `Unclear` answer counts as taken: the rig's ALTO-1 and ALTO-2 answer
    `HaltCover` within 20 ms and stop, but no record shows the words they answer with (#3914). Each try waits at most 2 s for the port to take the command
    (`SerialLink::write_all()`), then at most 1 s for the answer, under `command_mutex_` only. An accepted stop sets the frame's `halted`, which reads
    `Unknown` instead of `Moving` while the motor runs down; the poll drops it at the first stopped frame, so a later
    move from outside reads `Moving`.
  - A Disconnect waits for a command that holds `command_mutex_`, so a Connect right after it finds the port free. An
    `OpenCover` or `CloseCover` (and a GIOTTO light command) that takes the lock after the Disconnect sends nothing
    and throws `NotConnected`.
  - `CalibratorState`, `CalibratorChanging`, `Brightness` and `MaxBrightness` are static (no calibrator) and read no
    frame.
- **GIOTTO** (`primalucelab_giotto_{link,driver}.cpp`): protocol summary, sources and what is unconfirmed in
  `AlpacaCore/external/PrimaLuceLab/GIOTTO-protocol.md` (INDI `giotto.cpp` and the GIOTTO manual; no vendor driver
  read). A CoverCalibrator with a calibrator and no cover: the cover members check the connection, then answer
  `MethodNotImplemented`, and `CoverState` is `NotPresent` (the Gemini Flat Panel's shape). Every key is unit-wide.
  Connect reads `MODNAME`, `MAX_BRIGHTNESS`, `SWVERS` and `SN` and writes nothing; a `MODNAME` without `GIOTTO`, or
  no `MAX_BRIGHTNESS` of 1 or more, is refused. `CalibratorOn(b)` sets `BRIGHTNESS` b, then `LIGHT` 1;
  `CalibratorOff` sets `LIGHT` 0 and leaves the level; `CalibratorOn(0)` is on at zero (`NotReady`, then `Ready`).
  The panel fades about 0.5 s after a light-on or a level change (rig, GIOTTO 150): `NotReady` from `CalibratorOn`
  until a poll reads `LIGHT_STATUS` other than `fading`, 5 s at most (`kFadeLimit`). A negative level is
  `InvalidValue` before the connection check, one above `MaxBrightness` after it. A refused set throws
  `DriverException`; an unanswered one is no error at once (INDI's `LIGHT` set reads no reply): `CalibratorOn` then reads
  `NotReady`, and the first poll asked after the command checks `LIGHT` and `BRIGHTNESS`, which read the new values
  from the start of a fade (rig). A panel that shows something else never got the command: `CalibratorState` reads
  `Error` and `CalibratorChanging` throws until the next command or a reconnect. A change after that poll is an
  outside one. Disconnect leaves the light as it is. The GIOTTO link claims its port under its own owner name `PrimaLuceLab
  GIOTTO` (decision 0017 rule 4): the ALTO and focuser scans skip a connected GIOTTO's port, and the GIOTTO scan
  counts it without a probe. Fake: `tests/fake_primalucelab_giotto.h` (errors as `Error:` lines, as the rig's GIOTTO
  writes); cases in `test_primalucelab_giotto.cpp` (the shared ones in `test_primalucelab_units.cpp`), in `alpacacore_primalucelab_tests`.
  - Served state per getter ([decision 0010](../../docs/decisions/0010-snapshot-served-state.md) rule 6). The poll
    reads `LIGHT` with `BRIGHTNESS` (one get), then `LIGHT_STATUS`, every 500 ms, and a frame is stale once it is older than 1 s (two poll periods);
    stale alone never refuses. A `CalibratorOn` or `CalibratorOff` the unit took writes its result into the frame at
    once and drops a poll already in flight. Three failed polls in a row latch a fault; the next good poll clears it.
    A fault that stands for `util::kLinkStalenessBound`, or a port gone at once, loses the link, and its loss time is
    stamped once and consumed by the next Connect
    ([decision 0009](../../docs/decisions/0009-link-loss-and-relink-policy.md) rule 3).
  - `CalibratorState`: `Error` after an unanswered command the panel does not show; `Off` while the frame's `LIGHT` is 0; while lit, `NotReady` while the frame is fading (a
    `CalibratorOn` writes a fading frame when the unit reports `LIGHT_STATUS`; the fade's start is kept across polls
    and ends at `kFadeLimit`), else `Ready`. A stale frame is served as the last reading. A latched fault reads
    `Unknown`; a lost link throws `NotConnected`.
  - `CalibratorChanging`: true exactly while `CalibratorState` is `NotReady`; a latched fault throws
    `DriverException`, a lost link `NotConnected`.
  - `Brightness`: the frame's `BRIGHTNESS` while lit, 0 while dark (ICoverCalibratorV2); a stale frame is served as
    the last reading. A latched fault throws `DriverException`; a lost link `NotConnected`.
  - `MaxBrightness` is read once at connect, and `CoverState` (`NotPresent`) and `CoverMoving` are static; none reads
    a frame.
