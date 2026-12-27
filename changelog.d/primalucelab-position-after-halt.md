### Fixed

- **A PrimaLuceLab ESATTO reports the position it really stopped at after a Halt** (issue #3599). After `MOT_STOP` the ESATTO firmware (3.05.28) keeps every position value stale, up to 6713 steps off on an ESATTO 2 and on the start position after a short move, until it is asked for `ABS_POS`. After a Halt the focuser driver now sends that request once the motor reports stopped, reads the position from `POSITION_STEP`, and keeps `IsMoving` true until the stopped position has held for 500 ms (5 s at most). The SESTO SENSO 3 and SC were not affected and report the same as before.
