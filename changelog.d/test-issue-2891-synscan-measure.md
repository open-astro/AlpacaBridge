### Added (tests)

- Cover the configured SynScan mount index during serial discovery and the error retained when an unconfirmed GOTO fails all three stop checks.

- Check both position getters after a successful Park if its final measurement fails.

- Verify landing corrections on both pier sides and the motor directions reported by the fake handset.

### Changed

- Reuse the probe log buffer when SynScan serial discovery finds a handset.
