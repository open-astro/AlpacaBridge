### Added (tests)

- Cover AM mount discovery on serial and Wi-Fi, reply parsing, transport loss, guide pulse limits, and telescope motion and time reporting. The mount tests use pseudo-terminals and loopback sockets.
- Cover ASI camera sensor patterns and readout controls, accessory discovery and link failures for EAF focusers, EFW wheels and CAA rotators, dew heater SDK errors, and ASIAIR Plus PWM write failures. These tests use fake devices. (#2895)
