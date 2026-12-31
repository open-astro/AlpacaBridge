### Fixed
- **SVBONY camera selection survives a USB reorder** (AlpacaCore and web UI, issue #4330). The first successful connection saves the camera serial when the SDK lists one. If that camera is absent, the bridge refuses to connect to the camera at its old index. Change the index in the web form to select a replacement.
