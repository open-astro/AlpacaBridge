### Fixed

- **Gemini flat panel: a light command that is cut off no longer reads as done** (#4098). When the cable came out while an app asked for `CalibratorChanging` or `CalibratorState`, the driver could answer `false`, `Ready` or `Off`. It now checks the connection again and raises `NotConnected`.
