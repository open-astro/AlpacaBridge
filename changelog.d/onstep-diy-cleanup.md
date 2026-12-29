### Fixed

- **OnStep: Azimuth reads 0 at home, not 360** (AlpacaCore, vendor `onstep`): OnStepX 10.30h answers `:GZ#` `360*00:00` at the home position, so Azimuth and the polled frame said 360.0. The wrapper now wraps the azimuth into [0, 360) once.
- **OnStep: a GOTO refused at an open limit switch says so** (AlpacaCore, vendor `onstep`): OnStepX answers `:MS#` '6' for an open limit switch as well as for a target outside the limits. With `:GU#` general error 3 showing, the refusal now ends "outside the limits (:GU# general error 3, at a limit switch)", as the Tracking refusal does.
- **OnStep: Park right after a controller boot** (AlpacaCore, vendor `onstep`): OnStepX refuses `:hP#` with code 17 (controller in standby) while the motors are off, which is the state after a boot. On OnStepX the driver now turns tracking on (`:Te#`, which enables the mount) and sends `:hP#` once more; if that is refused too, it sends `:Td#` and names the second code. OnStep 4.x is unchanged.
- **OnStep: the stop check waits for a slow mount** (AlpacaCore, vendor `onstep`): the verified stop gave up after 3 s, but OnStepX brakes over `SLEW_ACCELERATION_DIST` (5 degrees by default), 6.7 s from full slew at 1.5 deg/s, so AbortSlew and the MoveAxis cap could report "the stop failed" while the axis was still braking. The budget is now the slowest stop OnStepX makes at the base slew rate read at connect plus 2 s: 20 / base rate + 2 s (22 s at the default 1.0 deg/s, 15.3 s at 1.5 deg/s), never under 3 s and at most 25 s. OnStepX keeps the braking distance at every slew-speed preset (0.5x-2x of the base rate, set at run time), so a MoveAxis stop at the 0.5x preset brakes longest, 20 s at 1.0 deg/s; a base rate under about 0.87 deg/s hits the cap and can still report "the stop failed" while it brakes. The stop is sent at 0 s and resent at about 1 s and 2 s as for every driver; a longer budget only lets the check keep watching, without more stops, until the mount is still or the budget ends. `util::StopVerifier` and `util::run_verified_stop()` take an optional budget; every other driver keeps 3 s.

### Changed

- **OnStep: the LST note** (docs): the ~85-minute LST error with a non-zero UTC offset was not reproduced on OnStepX 10.30h or 10.23a after #4082; the driver still sends UTC with offset 0 because it is simple and skips the firmware's zone and DST handling. Comment and docs only.
- **OnStep: status poll takes its token first** (AlpacaCore, vendor `onstep`): `poll_tick()` calls `begin_poll()` before `read()`. Both ran under the same lock, so nothing changes.

### Added (tests)

- **OnStep cleanup cases**: Azimuth 360 at home, a GOTO refused with '6' at an open limit switch, Park after a standby refusal (taken, refused again, 4.x), the stop check's budget (shared and OnStep: AbortSlew and the MoveAxis cap), and this driver's own FindHome after a GOTO.
