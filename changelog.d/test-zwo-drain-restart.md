### Fixed (tests)

- **A ZWO guide pulse test no longer fails on a busy machine** (AlpacaCore). The test stopped the simulated clock before the first pulse had ended, so the second pulse was never sent. It now moves the clock until the second pulse goes out.
