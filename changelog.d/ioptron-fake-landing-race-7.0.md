### Fixed (tests)

- **The iOptron landing test no longer fails at random in CI**: the fake mount could write the landing position of a GOTO after the test had set its own position, so the driver saw the mount on target too early. The fake now finishes a command before the test sets or reads its state. This is the test-only fix that `main` already has.
