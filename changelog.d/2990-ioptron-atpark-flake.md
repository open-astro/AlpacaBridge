### Fixed (tests)

- **iOptron: the "driver reads AtPark after Park over the model" case no longer fails now and then** (iOptron tests, issue #2990): the case advanced the fake clock before the state poll had parked on it, so the poll never sampled the parked mount. The case now waits for the poll and the clock-sync body to park first (`wait_for_ioptron_connect_parked()`).
