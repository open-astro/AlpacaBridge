# Cover moves are reported as they are

Status: accepted

## Context

Four motorized covers have no stop command: the Deep Sky Dad FP1/FP2, the Gemini Rev2 and Pro panels and the WandererCover. Their `HaltCover` answered success and only stopped reporting the move, so a client read `CoverMoving` false while the motor still ran. `CoverMoving` also read false after a failed move and while the link was faulted, and `CalibratorChanging` read false after a failed light command, so a client polling either one took a failure for a finished operation.

The fake `HaltCover` came from ConformU 4.3.0, which first halted a cover mid-move and logged an issue for `MethodNotImplemented`. ConformU 4.4.0 and later call `HaltCover` on a cover at rest first and accept `MethodNotImplemented` there: 4.6.0-rc.1, the pinned version, logs it over Alpaca as OK, "Optional member returned a NotImplementedException error.", and skips the mid-move test.

Decided 2026-12-22 on issue #3914.

## Decision

- **HaltCover says whether the motor can stop.** A driver whose device has no stop command raises `MethodNotImplemented` and changes nothing, so the move stays reported for as long as the motor runs. A driver whose device has one reports the cover stopped only once the device accepted the stop.
- **CoverMoving and CalibratorChanging never answer false for "cannot tell".** They raise the kept failure of the last operation, and raise while the link is faulted. `CoverState` and `CalibratorState` have words for both (`Error` and `Unknown`) and answer with them.
- **A state with no motion behind it stays an answer.** A cover at rest part-way reads `CoverState` `Unknown` and `CoverMoving` false.

## Rules

1. `halt_cover()` of a driver whose device has no stop command checks the connection, then throws `MethodNotImplemented`, and changes no cover state. Scope: `AlpacaCore/src/vendors/**`. Checked by: `AlpacaCore/tests/test_deepskydad_covercalibrator.cpp`, `AlpacaCore/tests/test_gemini_flatpanel.cpp` and `AlpacaCore/tests/test_wandererastro_covercalibrator.cpp` (the "HaltCover is not implemented" cases), review (a `halt_cover()` that sends nothing and returns).
2. `halt_cover()` of a driver whose device has a stop command sends it while the link is only faulted, sends an unanswered stop again a bounded number of times, and throws `DriverException` with the move still reported when the device never accepts it. Scope: `AlpacaCore/src/vendors/**`. Checked by: `AlpacaCore/tests/test_primalucelab_alto.cpp` (the stop cases), review (a stop result that is dropped, or a getter that waits for the stop).
3. `get_cover_moving()` throws `DriverException` after a failed move and while the link is faulted, where `get_cover_state()` answers `Error` or `Unknown`. Scope: `AlpacaCore/src/vendors/**`. Checked by: `AlpacaCore/tests/test_deepskydad_covercalibrator.cpp`, `AlpacaCore/tests/test_gemini_flatpanel.cpp`, `AlpacaCore/tests/test_wandererastro_covercalibrator.cpp`, `AlpacaCore/tests/test_primalucelab_alto.cpp`, `AlpacaCore/tests/test_remotealpaca_covercalibrator.cpp`, review (a `get_cover_moving()` that is only `get_cover_state() == CoverState::Moving`).
4. `get_calibrator_changing()` of a device with a calibrator throws `DriverException` after a failed background light command and while the link is faulted. Scope: `AlpacaCore/src/vendors/**`. Checked by: `AlpacaCore/tests/test_gemini_flatpanel.cpp`, `AlpacaCore/tests/test_primalucelab_units.cpp`, `AlpacaCore/tests/test_deepskydad_covercalibrator.cpp`, `AlpacaCore/tests/test_wandererastro_covercalibrator.cpp`, `AlpacaCore/tests/test_remotealpaca_covercalibrator.cpp`, review (a fault caught and answered false).

## Alternatives rejected

- **Keep the fake HaltCover.** It satisfied ConformU 4.3.0, and it told a client that a moving cover was still.
- **HaltCover raises InvalidOperation while the cover moves.** The device can never do it, so the code that says so is `MethodNotImplemented`; `InvalidOperation` invites a retry.
- **CoverMoving true after a failure.** A client that waits for false would wait forever.
- **CoverMoving false after a failure, with the failure in CoverState only.** The ASCOM async FAQ has the completion property raise, and a client may poll `CoverMoving` alone.

## Consequences

- A client that calls `HaltCover` on one of the four covers now gets an error, and one that polls `CoverMoving` or `CalibratorChanging` must handle an error there.
- `DeviceState` leaves out a member that raises, so it has no `CoverMoving` after a failed move; `CoverState` `Error` is still in it.
- ConformU 4.3.0 and older log an issue for `HaltCover` on the four covers. The pinned version logs none, so no report needs an accepted issue.
- The committed ConformU reports of the four covers show the old `HaltCover` result; the next hardware run replaces them.

## How to reverse

Give each of the four drivers a halted flag that hides the move from `CoverState` and `CoverMoving`, return from `halt_cover()`, and answer false from the two changing members on a failure. Update the vendor files and the cases named in the Rules. Clients that learned to handle the errors keep working.

## Links

- Issue [#3914](https://github.com/open-astro/AlpacaBridge/issues/3914).
- [Link-loss and relink policy](0009-link-loss-and-relink-policy.md) (when a fault becomes a lost link) and [Snapshot-served state](0010-snapshot-served-state.md).
- Owner of the shared rule: [ASCOM contract](../../.github/instructions/ascom-contract.instructions.md#a-cover-is-reported-as-it-is-covercalibrator-drivers).
