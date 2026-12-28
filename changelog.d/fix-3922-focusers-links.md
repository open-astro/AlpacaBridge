### Breaking changes

- **A DSLR in a mode with no shutter speed and no bulb raises InvalidOperation for ExposureMin and ExposureMax** (AlpacaCore, issue #3922): they reported 0.001 s and 30 s, which the camera did not offer, and StartExposure raised NotImplemented. All three now raise InvalidOperation with a text that names the mode dial. **After upgrading:** if a client shows this error, set the camera's mode dial to M, then disconnect and connect again.

### Fixed

- **An Astroasis focuser Move that races a Disconnect is never sent to position 0** (AlpacaCore, issue #3922): the Disconnect set the driver's MaxStep to 0 while the Move was checking its target against it, so the motor could run to 0. MaxStep now keeps its value through a Disconnect.
- **A Celestron focuser Halt or Move behind a poll that times out reaches the motor** (AlpacaCore, issue #3922): the driver cleared the serial stream and sent the command as two steps, and a poll that timed out between them refused the command with nothing sent. Both steps now run in one hold of the link. A calibration abort gets the same fix.
- **Disconnect ends a pending OnStep focuser, rotator or switch connect** (AlpacaCore, issue #3922): these connects ran to the end of the connect timeout. A controller that does not answer also no longer holds up the connect of a device on another controller.
- **An OnStep device can connect while the last device on the same controller disconnects** (AlpacaCore, issue #3922): the connect could be refused because the closing link still held the serial port. It now waits for the close.
- **IsMoving stays true for a Move back to the last polled position** (AlpacaCore, issue #3922): on the Astroasis, QHY and OnStep focusers and the OnStep rotator, a second move before the next poll could read IsMoving false while the motor ran. It now reads true until the next poll.
- **A Jackery connect ends on time when many Bluetooth devices are near** (AlpacaCore, issue #3922): the 30 s scan and the 60 s connect limits were not checked while other devices' adverts kept arriving.
- **A DSLR bulb exposure closes the shutter when the open command fails** (AlpacaCore, issue #3922): the camera can open the shutter and still report an error, and no close was sent. The driver now sends the close and reports the open's error. The mirror lock-up presses get the same fix.
- **A DSLR with no exposure control no longer reports invented exposure limits** (AlpacaCore, issue #3922): ExposureMin, ExposureMax and StartExposure say what to change on the camera. For the upgrade step, see Breaking changes.
