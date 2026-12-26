### Fixed (CI)

- **The weekly mutation run can finish again** (run 51933180844): the test suite grew, so the clean run of the WeeWX, Astroasis and GPhoto rows passed its 30 s limit, and six Celestron rows reached the 360-minute job limit. The clean-run limits now leave room for every driver that was near its own, and the six Celestron rows are twelve. A mutant's test run now ends at its first failed check, because one failure already decides it.
