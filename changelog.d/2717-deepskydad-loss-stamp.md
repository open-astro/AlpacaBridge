### Fixed
- **Deep Sky Dad flat panel: a lost link is stamped once** (AlpacaCore, vendor `deepskydad`, issue #2717, PR #3394): the driver records the time of the first lost-link detection and the next Connect clears it, as decision 0009 rule 3 asks. This note was missing from PR #3394.
