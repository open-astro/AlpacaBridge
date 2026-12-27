### Breaking changes
- **A software update is refused while the rig works** (AlpacaHTTP): `POST /management/v1/update/install` and **Install Update** in the web UI now fail with `InvalidOperation` while a connected camera takes an exposure, while a connected mount slews, pulse-guides or tracks, or while a connected camera or mount does not answer what it does. The message names the device and what it does. Before, the update started and its restart ended the exposure and dropped the mount link. The server asks again right before the update unit is started, and it does not stop or move anything. A disconnected device does not refuse the update. **After upgrading:** stop tracking and let the exposure finish before you press Install Update.

### Added
- **The update status says whether the rig is busy** (AlpacaHTTP): `RigBusy` in the `/management/v1/update/` answers is the text that an install would be refused with now, or `null` when the rig is free.

### Added (tests)
- **When the rig counts as busy, and that an update waits for it** (AlpacaHTTP): `test_rig_busy` covers every camera and mount state, unreadable and disconnected devices; cases in `test_software_update`, `test_routing` and `update.test.js` cover the refusal, that the rig is asked last, and what the card shows.
