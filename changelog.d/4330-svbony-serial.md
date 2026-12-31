### Breaking changes
- **Clearing a saved camera serial requires an explicit selector** (AlpacaHTTP, issue #4330). When editing a camera of the same vendor, send a valid index or camera ID if you remove its serial. Enter zero to select the first camera.
- **Camera edits must wait for a connection change to finish** (AlpacaHTTP, issue #4330). If a camera is connecting or disconnecting, wait until Connecting is false and open the edit form again. The form also asks you to reopen it if the camera learned a serial while you edited.

### Fixed
- **SVBONY camera selection survives a USB reorder** (AlpacaCore and web UI, issue #4330). The first successful connection saves the camera serial when the SDK lists one. If that camera is absent, the bridge refuses to connect to the camera at its old index. Change the index in the web form to select a replacement. For edits during connection changes, see Breaking changes.
