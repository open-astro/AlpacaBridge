### Fixed (tests)
- **The SynScan #2416 pulse-supersede case no longer fails `1 == 2` for the synchronous slew**, AlpacaCore tests. Its synchronous leg went on after the first of the stop's two zero-rate commands and counted the stops before the second one reached the fake (CI shard 2/3 on PR #2911). The leg now waits for both commands.
