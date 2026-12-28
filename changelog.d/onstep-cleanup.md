### Added (tests)

- **OnStep: tests for the home and GOTO stop codes and the Alt/Az first-GOTO correction** (AlpacaCore): a code 3 frame in the sense-offset move after a switch home fails the home on 10.30e and 10.30h (#4108), a GOTO whose end frame has a general error that is no limit stop (8 to 11) is judged as usual with no stop-code suffix (#4112), a correction after a failed Alt/Az read names an unknown distance, and a plain `:MS#` with no reply is stopped and refused as `InvalidOperation` (#3867). The first-GOTO fragment now counts sixteen `[altaz-correction]` cases.

### Changed

- **OnStep: one version check for the rate-offset and home re-zero rules, and the limit-sense code by name** (AlpacaCore): `rate_offsets_settable_version()` and `home_rezeroed_on_stop_version()` share one "OnStepX 10.30 patch letter at least X" helper, with the same answer for every version reply, and the two literal `3`s for the limit-sense code use `kGeneralErrorLimitSense`. No behaviour change. The OnStep instructions say that `Tracking=true` is accepted with a limit switch open, that a switch home is re-zeroed only before upstream 76a6e0a8 (10.30f), and that the mount fake keeps the `:SG#` timezone; the fakes cite the firmware for the `:SG#` range and the order of the connect writes.
