### Fixed (tests)
- Advance the fake clock by 900 ms in the UTCDate test. The old 90-second jump could expire the link before the elapsed-time assertion. The test still checks exact readback and reconnect clearing.
