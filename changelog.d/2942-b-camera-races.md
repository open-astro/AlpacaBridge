### Changed
- **SVBONY camera: IsPulseGuiding reads the drain flag once** (AlpacaCore, issue #2942): the getter read `pulse_draining_` twice, once without the state lock and once under it; it now reads it once under `mutex_`, as the Player One camera does. The answer is the same, and the second branch is no longer reached only when a pulse starts between the two reads.

### Added (tests)
- **Deterministic cases for QHY and SVBONY camera race lines** (issue #2942): an AbortExposure during a reserved QHY StartExposure and during the QHY arm call, a PulseGuide on an SVBONY camera without guiding support, and an SVBONY Disconnect whose capture stop fails; each line was reached only by a stress storm before.
