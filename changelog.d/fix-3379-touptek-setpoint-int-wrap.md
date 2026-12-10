### Fixed

- **ToupTek camera SetCCDTemperature refuses a set point the SDK's int cannot hold** (ToupTek camera driver, issue #3379): the driver narrowed `lround(temperature * 10)` to `int` with no range check, so 429496730 C wrapped to a 0.4 C target and 1e300 C, NaN or infinity became 0 C, and the camera accepted them. A set point whose tenths fall outside the `int` range, or that is not a number, is now `InvalidValue` before the connection check, and the target stays as it was.
