### Fixed

- **IsMoving reads true after a focuser or rotator Move whose reply was lost** (AlpacaCore, issue #3922): the motor could run while IsMoving read false. The Move still fails with an error, and IsMoving now reads true until the driver has measured the device again. This applies to the QHY, OnStep, Astroasis, Celestron and Remote Alpaca focusers and to the OnStep and Remote Alpaca rotators. On the ZWO EAF, ZWO CAA and ToupTek AAF, a Move or a Halt that failed left the old state in place for up to 0.1 s.
- **A focuser Move that comes during a Halt no longer reads as stopped** (AlpacaCore, issue #3922): on the Astroasis, Celestron and Gemini focusers, the Halt could set IsMoving to false after the new Move had started the motor.
- **PrimaLuceLab: a command that could not be sent fails at once** (AlpacaCore, issue #3922): a Move, a Halt, a cover move or a light command that the serial port did not take was reported as successful, and IsMoving read true although the motor never got the command. The ALTO cover stop is still sent up to three times.

### Added (tests)

- **Lost move replies** (issue #3922): cases for each driver above, for moves that were refused or never sent, and for a Move during a Halt.
