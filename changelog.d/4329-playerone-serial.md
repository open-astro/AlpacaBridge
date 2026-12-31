### Breaking changes

- **Player One and iOptron iCAM cameras keep their serial number** (issue #4329). Check each saved index before the first connection. The bridge then remembers the camera and refuses to open a different one if the list changes. Clear the serial number to choose another camera by index. Cameras without serial numbers still use the index.
