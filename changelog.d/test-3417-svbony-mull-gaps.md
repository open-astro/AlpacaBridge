### Added (tests)

- **SVBONY catalog factory cameraIndex**, issue #3417. The SVBONY catalog factory gains an overload over an injected SVBONY SDK seam (`register_svbony_camera_factory`), as the Altair and ZWO camera factories have, and a new case, "SVBONY Camera Driver - the catalog factory passes the configured cameraIndex", checks that the factory hands the configured index to the driver. It kills the two `config.get(kSvbonyCameraIndex)` Mull survivors, and the SVBONY baseline drops their two `skipped-gap` entries. No behaviour change.
