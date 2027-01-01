### Breaking changes
- **A damaged SVBONY camera selector can require a new selection** (AlpacaHTTP, issue #4330). At startup the bridge saves `-1` in place of an invalid index when it has no serial. If the serial has the wrong JSON type, the bridge removes it and saves `-1` as the index. **After upgrading:** Choose the camera again before connecting.
- **Clearing a saved camera serial requires an explicit selector** (AlpacaHTTP, issue #4330). **After upgrading:** When editing a camera of the same vendor, send a valid index or camera ID if you remove its serial. Enter zero to select the first camera.
- **Camera edits must wait for a connection change to finish** (AlpacaHTTP, issue #4330). **After upgrading:** If a camera is connecting or disconnecting, wait until Connecting is false and open the edit form again. The form also asks you to reopen it if the camera learned a serial while you edited.

### Fixed
- **SVBONY camera selection survives a USB reorder** (AlpacaCore and web UI, issue #4330). The first successful connection saves the camera serial when the SDK lists one. If that camera is absent, the bridge refuses to connect to the camera at its old index. Change the index in the web form to select a replacement. For edits during connection changes, see Breaking changes.
