### Fixed (tests)
- **Celestron NexStar tests: a clock step waits for a blocking slew that has just started** (AlpacaCore, issue #3712): the fake clock did not know the slew's thread before its first wait, so on a busy runner the test used up its steps while the slew was still on its first exchanges.
