### Added (tests)

- **Random command and link fault sequences for the SynScan, Celestron NexStar and Sky-Watcher mounts**, AlpacaCore, issues #3549 and #3550. These are the tests that #3548 added for the other mounts: random commands to a fake mount, five kinds of link fault, and a check that the driver never reports a moving mount as stopped. Pull requests run three fixed seeds for each mount, and the nightly job runs 128 new ones. The first runs found two driver defects: #3709 and #3710.
