### Fixed (tests)

- **ZWO tests check guide pulses and USB removal** (AlpacaCore, issue #3706). The telescope test checks that a manual move drops a queued guide pulse. The filter wheel and rotator tests check that a lost USB link causes no extra status read warning.
