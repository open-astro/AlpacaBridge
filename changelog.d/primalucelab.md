### Added

- **PrimaLuceLab ESATTO and SESTO SENSO 3 focusers and the ARCO rotator** (AlpacaCore, new vendor `primalucelab`): a Focuser driver (`MOT1`) and a Rotator driver for the ARCO plugged into the focuser's rotator port (`MOT2`), sharing one serial session over the focuser's USB port (115200 8N1, PrimaLuceLab's JSON protocol). The protocol and the connect checks come from PrimaLuceLab's own ASCOM driver 3.7 (firmware floor 3.05.21 for the ESATTO and 1.00.00 for the SESTO SENSO 3, a focuser that needs calibration refused, `GOTO` moves, `MaxStep` from the last calibration, the vendor's step-size table), the ARCO side from INDI. The ARCO's own frame is never moved: Sync is a stored offset (decision 0008) and Reverse is the driver's, so moves stay inside the ARCO's -180..+180 travel. Configured with an explicit port or auto-detect by focuser index in the web UI; the focuser and its ARCO are added as two devices. Not yet validated on hardware.

### Added (tests)

- **PrimaLuceLab cases** (AlpacaCore): `test_primalucelab_focuser.cpp` and `test_primalucelab_rotator.cpp` over a pty fake ESATTO with an ARCO on a fake clock (defaults, metadata, the vendor driver's connect checks, reply markers and firmware warning lines, braking, the move hold and the ARCO's settle window, Sync and Reverse, the shared session, a disabled ARCO port, cable pull and stale-fault link loss), the `[stress]` registration, the contract sweep tier 1 entries, tier 2 hosts and tier 3 recipes, the fake ConformU server rows and the configuration round trip in `test_routing`.
- PrimaLuceLab focuser: a move no longer reads as finished during the ESATTO's pause short of the target
  before its final approach (ConformU "Move ended ... steps away from the expected position"), and a
  status frame costs fewer serial exchanges so DeviceState answers faster.
- ConformU 4.6.0-rc.1 validation on hardware: PrimaLuceLab ESATTO 2" LP focuser and ARCO 2 rotator (0 errors,
  0 issues, 0 timing issues).
