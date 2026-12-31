### Breaking changes

- **Player One and iOptron iCAM cameras keep their serial number** (issue #4329). Check each saved index before the first connection. The bridge then remembers the camera and refuses to open a different one if the list changes. Clear the serial number to choose another camera by index. Cameras without serial numbers still use the index.
- **Wait for a camera to finish connecting or disconnecting before editing it**. The bridge refuses the edit during that transition so a serial learned during connection cannot leave the saved and active cameras out of sync.
