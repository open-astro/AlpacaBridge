### Fixed

- **`attacheddevices` now marks a configured Player One or ToupTek camera as configured**, issue #3868. Those camera entries save only `cameraIndex`, and the listing matched cameras by serial number alone, so such a camera always read `"Configured": false` and a setup flow offered it again. A camera entry without a `serialNumber` field now names the camera at its saved index; ZWO entries still bind by serial.
