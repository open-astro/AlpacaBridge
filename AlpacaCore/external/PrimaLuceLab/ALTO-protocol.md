# PrimaLuceLab ALTO serial protocol

What the `primalucelab` CoverCalibrator driver sends to an ALTO telescope cover motor, and where each fact comes
from. PrimaLuceLab publishes no protocol document. Sources, neither copied, both read:

- **INDI** (primary): `drivers/auxiliary/alto.cpp` and the `ALTO` class of `drivers/focuser/primalucacommandset.cpp`
  (LGPL-2.1+, master of 2026-12-06).
- **ALTO manual** (PrimaLuceLab ALTO software package 1.4): the models, the USB bridge and the cable layout.

The framing is the one the focuser uses (`ESATTO-ARCO-protocol.md`, "Framing"), on the same request handling
(`primalucelab_transport.cpp`). What the rig showed on an ALTO-1 and an ALTO-2 is in "Observed" at the end; no
ALTO-3 or ALTO-3L is on hand, so those stay untested. What is still marked **unconfirmed** was not seen on the rig.

## Link

- The ALTO's USB-C port: a Silicon Labs CP2102N USB-UART bridge (`10c4:ea60`, product "CP2102N USB to UART Bridge
  Controller"; the descriptor names no PrimaLuceLab product), 115200 8N1, no handshake.
- The ALTO is also a USB and 12 V passthrough for a GIOTTO flat panel. The GIOTTO behind it is a second USB serial
  device with its own port (manual: "recognized by the control computer as separate devices"), and on the rig both
  ports exist without either 12 V cable plugged in. This driver never talks to the GIOTTO.
- Models: ALTO-1, ALTO-2, ALTO-3 and ALTO-3L, sized to the GIOTTO they carry (manual). The driver treats them alike;
  the rig run covers the ALTO-1 and the ALTO-2, and the ALTO-3 and ALTO-3L stay untested.
- The CP210x is a common chip, so the scan probes every CP210x port with `MODNAME` and keeps the ones naming an ALTO.

## Unit (node-less)

| Key | Use |
| --- | --- |
| `MODNAME` | model: `ALTO1` and `ALTO2` on the rig. INDI reads it only to log it; this driver refuses a unit whose `MODNAME` does not contain `ALTO` (case, spaces, `-` and `_` ignored) |
| `SWVERS` | object; `SWAPP` is the firmware (`1.03.11` on both rig units, beside `SWWEB` `1.01`), read for the web UI. No firmware floor is known, so none is applied |
| `SN` | serial number, read for the description |

## Cover motor (`MOT1`)

| Request | Use |
| --- | --- |
| get `POSITION` | 0..100 between the calibrated closed (0) and open (100) positions (INDI's property range) |
| get `STATUS` | object; `MST` is `stop` when still. INDI ends a park when `MST` reads `stop`; the driver also reads `BUSY` as the focuser does |
| set `POSITION` n | move to n. INDI parks with 0 and unparks with 100, and ends a move when `POSITION` equals the target |
| cmd `MOT_STOP` "" | stop. Both rig units answer within 20 ms and do not refuse it (ConformU, HaltCover 0.015-0.018 s); that the answer says `"done"` is **unconfirmed**. Sent again when unanswered, three times in all |
| cmd `CAL_ALTO` ... | calibration (`Init`, `Open_Slow`/`Open_Fast`, `Close_Slow`/`Close_Fast`, `StoreAsClosedPos`, `StoreAsMaxOpenPos`). **Never sent** by this driver: calibrate in PrimaLuceLab's software |

The driver asks `POSITION` and `STATUS` in one get where the unit answers both, else one key at a time (the focuser's
status frame); both rig units answer both in one get. A cover move is Open at 100 and Closed at 0 with the motor
still; a still ALTO reads exactly 0 and 100 on the rig. A full travel takes about 35 s (ALTO-1) and 36 s (ALTO-2);
the driver bounds a move at 120 s, which leaves room for the larger ALTO-3 and ALTO-3L.

## Not used

- The ALTO's motion speed setting (INDI's `MotionSpeed`) and calibration.
- An uncalibrated ALTO: how it answers a `POSITION` set is **unconfirmed**; a refused set is reported as "check it is
  calibrated".

## Observed on an ALTO-1 and an ALTO-2 (fork rig, 2026-12-07)

- Each ALTO shows up as a USB 2.0 hub (SMSC `0424:2514`) with two CP2102N bridges behind it: port 1 is the ALTO,
  port 2 the GIOTTO plugged into it (`MODNAME` `GIOTTO`, firmware 1.03.09). The ALTO scan's `MODNAME` probe keeps
  the ALTO and skips the GIOTTO.
- ALTO-1: `MODNAME` `ALTO1`, `SN` `ALTO100009`, calibrated travel 0..238254 steps. ALTO-2: `MODNAME` `ALTO2`, `SN`
  `ALTO200215`, 0..253937 steps. `MOT1` also reports `SUBMODEL` (the same as `MODNAME`), `CAL_STATUS` and `NTC_T`.
- A `POSITION` set answers `"done"` at once. `STATUS.MST` then runs `acc`, `CstSpeed`, `dec`, `stop` with `BUSY` 1
  until the end, and `POSITION` counts evenly (about 0.33 s a point on the ALTO-1); the motor reads running within
  0.04 s, well inside the driver's 3 s start grace.
- A get of `POSITION` or `STATUS` without `MOT1` is refused with `ERROR: Obj's name not found or invalid command`
  (upper-case `ERROR`, where the GIOTTO writes `Error:`). The driver always asks under `MOT1`.
- ConformU 4.6.0 (build 56430), Linux arm64: 0 errors, 0 issues, 0 timing issues on both units; OpenCover 35.0 s and
  CloseCover 34.6 s (ALTO-1), 36.5 s and 36.1 s (ALTO-2), and HaltCover during a move leaves the cover still.
