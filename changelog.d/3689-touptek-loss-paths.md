### Fixed

- **ToupTek and Altair cameras: more calls find a pulled camera** (AlpacaCore, issue #3689). A removal error from a gain, offset or readout mode write, from the readout mode read, from the exposure itself or from an abort now drops the link at once, as the other calls already did. A disconnected event that the SDK raises while Connect is still opening the camera is no longer lost. A readout mode write on a camera that is already lost is refused instead of sent to the SDK.
