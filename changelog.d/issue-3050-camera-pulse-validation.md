### Breaking changes

- **QHY, Player One, SVBONY and ToupTek cameras validate PulseGuide arguments first** (AlpacaCore, issue #3050). An invalid direction or duration returns InvalidValue even when the camera is disconnected or has no guide port.
