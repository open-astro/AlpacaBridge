### Breaking changes

- Celestron NexStar Park refuses a target that requires the disabled forced meridian flip. Select a park position reachable through the handset without the forced flip.

### Fixed

- Keep the five-degree limit on a first NexStar Sync when the handset gives an unrecognized alignment reply.
- Check the mount for NexStar Park completion during the eight-second client Slewing hold.
- Prevent a late NexStar slew-poll failure from overwriting the state of a newer motion.
- Preserve uncertain motion status when a NexStar stop verifier cannot start.
- Report a lost CGX USB link and release the port when input recovery detects an unplugged controller.

### Changed

- Read NexStar UTCDate from the cached handset clock. After an unanswered connect-time query, UTCDate raises InvalidOperation until a successful clock write or a later connection supplies the time.

- Reuse the NexStar probe log buffer during serial discovery and simplify the tracking-mode check for four legacy handset firmware versions.

### Added (tests)

- Cover NexStar, CGX USB and CGX AUX/TCP motion ownership, tracking, guiding, serial discovery, transport failures and recovery, and focus motor connection cancellation with simulated equipment.
