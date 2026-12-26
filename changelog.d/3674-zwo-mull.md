### Added (tests)

- **Weekly mutation testing for ZWO**, AlpacaCore, issue #3674. New fake-device tests cover mount commands, camera exposure and identity, accessory links, power ports and catalog settings. The weekly job checks the SDK wrappers against the fake C API and the rest of the driver against the main test suite. A new surviving mutation now fails the comparison.
