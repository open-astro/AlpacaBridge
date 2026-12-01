### Fixed

- ASI camera geometry retains the last accepted bin, size and position when SDK writes fail. The next exposure restores the sensor window before capture. Very large sensor dimensions are checked before padding a region or allocating an SDK download buffer. (#2895)
- A ZWO AM Park request stops before disabling tracking if the mount mode check fails. Older firmware that omits its mode flag is still supported. (#2895)
- ZWO AM mounts preserve a newly acknowledged client UTCDate when an older poll finishes. (#2895)

### Added (tests)

- Cover AM mount discovery over serial and Wi-Fi, disconnection during a reply, clock and site synchronization, guide pulses, motion deadlines, and reconnect handling. The tests use pseudo-terminals and loopback sockets. (#2895)
- Cover ASI camera sensor formats, device identity and SDK failures, accessory discovery and link handling for EAF focusers, EFW wheels, CAA rotators, and dew heaters, and ASIAIR Plus PWM write failures. The tests use simulated devices. (#2895)
