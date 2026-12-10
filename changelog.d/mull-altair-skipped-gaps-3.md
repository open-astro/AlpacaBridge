### Added (tests)

- **Altair catalog factory cameraIndex**, refs #3259. The Altair catalog factory gains an overload over an injected ToupTek SDK seam (`register_altair_camera_factory`), as the ZWO camera factory has, and a new case, "Altair Camera Driver - the catalog factory opens the configured cameraIndex", checks that the factory opens the configured camera. It kills the two `config.get(kAltairCameraIndex)` Mull survivors, and the Altair baseline drops their two `skipped-gap` entries. No behaviour change.
