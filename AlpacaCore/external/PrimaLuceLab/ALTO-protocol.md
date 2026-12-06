# PrimaLuceLab ALTO serial protocol

What the `primalucelab` CoverCalibrator driver sends to an ALTO telescope cover motor, and where each fact comes
from. PrimaLuceLab publishes no protocol document. Sources, neither copied, both read:

- **INDI** (primary): `drivers/auxiliary/alto.cpp` and the `ALTO` class of `drivers/focuser/primalucacommandset.cpp`
  (LGPL-2.1+, master of 2026-12-06).
- **ALTO manual** (PrimaLuceLab ALTO software package 1.4): the models, the USB bridge and the cable layout.

The framing is the one the focuser uses (`ESATTO-ARCO-protocol.md`, "Framing"), on the same request handling
(`primalucelab_transport.cpp`). Everything marked **unconfirmed** waits for the rig (an ALTO-1 and an ALTO-2; no
ALTO-3 or ALTO-3L is on hand, so those stay untested).

## Link

- The ALTO's USB-C port: a Silicon Labs CP210x USB-UART bridge (the manual: listed as "Silicon Labs CP210x USB to
  UART Bridge"), 115200 8N1, no handshake.
- The ALTO is also a USB and 12 V passthrough for a GIOTTO flat panel. The GIOTTO behind it is a second USB serial
  device with its own port (manual: "recognized by the control computer as separate devices"), and on the rig both
  ports exist without either 12 V cable plugged in. This driver never talks to the GIOTTO.
- Models: ALTO-1, ALTO-2, ALTO-3 and ALTO-3L, sized to the GIOTTO they carry (manual). The driver treats them alike;
  the rig run covers the ALTO-1 and the ALTO-2, and the ALTO-3 and ALTO-3L stay untested.
- The CP210x is a common chip, so the scan probes every CP210x port with `MODNAME` and keeps the ones naming an ALTO.

## Unit (node-less)

| Key | Use |
| --- | --- |
| `MODNAME` | model. INDI reads it only to log it; this driver refuses a unit whose `MODNAME` does not contain `ALTO` (case, spaces, `-` and `_` ignored). The exact string is **unconfirmed** |
| `SWVERS` | object; `SWAPP` is the firmware, read for the web UI. No firmware floor is known, so none is applied (**unconfirmed**) |
| `SN` | serial number, read for the description |

## Cover motor (`MOT1`)

| Request | Use |
| --- | --- |
| get `POSITION` | 0..100 between the calibrated closed (0) and open (100) positions (INDI's property range) |
| get `STATUS` | object; `MST` is `stop` when still. INDI ends a park when `MST` reads `stop`; the driver also reads `BUSY` as the focuser does |
| set `POSITION` n | move to n. INDI parks with 0 and unparks with 100, and ends a move when `POSITION` equals the target |
| cmd `MOT_STOP` "" | stop |
| cmd `CAL_ALTO` ... | calibration (`Init`, `Open_Slow`/`Open_Fast`, `Close_Slow`/`Close_Fast`, `StoreAsClosedPos`, `StoreAsMaxOpenPos`). **Never sent** by this driver: calibrate in PrimaLuceLab's software |

The driver asks `POSITION` and `STATUS` in one get where the unit answers both, else one key at a time (the focuser's
status frame). A cover move is Open at 100 and Closed at 0 with the motor still; that a still ALTO reads exactly 0
and 100 is **unconfirmed**. How long a full travel takes is **unconfirmed**, and may differ between the models'
sizes; the driver bounds a move at 120 s.

## Not used

- The ALTO's motion speed setting (INDI's `MotionSpeed`) and calibration.
- An uncalibrated ALTO: how it answers a `POSITION` set is **unconfirmed**; a refused set is reported as "check it is
  calibrated".
