### Added (tests)
- **The ZWO AM mount code always tests a stop on a closed link** (AlpacaCore tests): the refusal ran only when another test happened to lose the link at the right time, so the coverage check in CI could fail for a pull request that did not touch the ZWO driver.
