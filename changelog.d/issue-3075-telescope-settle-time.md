### Fixed

- Fix simultaneous reads and writes of SlewSettleTime on Bisque, Celestron NexStar, iOptron, OnStep and SynScan telescopes. A post-slew wait uses one snapshot of the configured interval. Issue #3075.
