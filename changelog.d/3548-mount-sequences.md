### Added (tests)

- **Random command and link fault sequences for the OnStep, iOptron and Bisque mounts**, AlpacaCore, issue #3548. Each test sends random commands to a fake mount, breaks the link in five ways, and checks that the driver never reports a moving mount as stopped. The ZWO AM test now shares the same code. Pull requests run three fixed seeds for each mount, and the nightly job runs 128 new ones. The first runs found three driver defects: #3700, #3701 and #3702.
