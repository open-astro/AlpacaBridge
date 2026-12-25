### Fixed

- **IsMoving reads true after a focuser or rotator Move whose reply was lost** (AlpacaCore, issue #3922): the motor could be running while IsMoving read false. The Move still fails with an error, and IsMoving now reads true until the driver has measured the device again. This applies to the QHY, OnStep, Astroasis, Celestron and Remote Alpaca focusers and to the OnStep and Remote Alpaca rotators. On the ZWO EAF, ZWO CAA and ToupTek AAF, a move or a Halt that failed left the old state in place for up to 0.1 s; that state is now dropped at once.
- **A focuser Move that comes during a Halt no longer reads as stopped** (AlpacaCore, issue #3922): on the Astroasis, Celestron and Gemini focusers, the Halt could set IsMoving to false after the new Move had started the motor.

### Added (tests)

- **Lost move replies** (issue #3922): cases for each driver above, for moves that were refused or never sent, and for a Move during a Halt.
