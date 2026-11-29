### Added (tests)

- **ToupTek driver line coverage**, ToupTek camera (also Altair), AAF focuser, AFW filter wheel and thermal switch, issue #2892. New `FakeToupTekSDK` cases reach every connect, disconnect, destructor, refusal and best-effort path of the ToupTek driver files, the `SharedOpenRefs` rollback and the ToupTek catalog and schema arms. The fake gains `aaf_get_fault` (one AAF read throws) and `last_guide_direction`, and the camera a `set_pulse_spawn_for_testing` seam.

### Changed

- **ToupTek connection checks run once, under the state lock**, ToupTek camera (also Altair), AFW filter wheel and thermal switch, issue #2892. Camera `ReadoutMode` and `Offset` writes and the AFW `Position` write no longer check `Connected` before taking the lock and again under it: the check under the lock is the only one, with the same error codes. Dead checks no input could reach are removed (the camera's square-binning and camera-info checks after a connect, the exposure body's null handle, the AFW slot count and connect-in-progress guards, the thermal switch's read-only element checks). A thermal switch read that a reconnect to another model races now answers `NotConnected`, as the write path already did, instead of `InvalidValue`.
