### Fixed

- **SynLink PWM udev rule no longer logs "invalid substitution type" every boot** (packaging): the `RUN` command in `99-skywatcher-synlink-pwm.rules` used the shell variables `$d` and `$f`, which udev reads as its own substitutions and flags as errors. They are now escaped as `$$d` and `$$f`, so `udevadm verify` passes. The dew heater ports were exported correctly before and still are (#3895).
