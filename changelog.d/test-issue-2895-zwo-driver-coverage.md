### Added (tests)

- Cover AM mount discovery on serial and Wi-Fi, reply parsing, transport loss, guide pulse limits, and telescope motion and time reporting. The mount tests use pseudo-terminals and loopback sockets.
- Cover ASI camera sensor patterns and readout controls, accessory discovery and link failures for EAF focusers, EFW wheels and CAA rotators, dew heater SDK errors, and ASIAIR Plus PWM write failures. These tests use fake devices. (#2895)

### Fixed

- ZWO ASI cameras now report InvalidValue for a malformed guide pulse even when disconnected or when the camera has no ST4 guide port. Valid pulses keep the existing connection and capability checks. (#2895)
