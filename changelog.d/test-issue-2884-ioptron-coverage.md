### Added (tests)

- **iOptron driver code runs in tests line for line**: the iEFW filter wheel, the iEAF/iAFS and iFR focusers, the iFR rotator, the iGuider camera, the mount's serial and network auto-detect and its protocol wrapper, issue #2884. The four serial auto-detect scans (`enumerate_iefw_ports`, `enumerate_ieaf_ports`, `enumerate_ifr_ports`, `enumerate_ioptron_ports`) take the by-id, raw node and sysfs directories they read (`catalog::AttachedDeviceRoots`, defaulting to the real ones), as do the by-index resolvers and the iEFW by-index factory, so a case scans a fake tree whose nodes link to the pty fakes. The mount's network sweep reads its known addresses, probe ports, interfaces and routing table through `iOptronScanHooks`, so a case runs it over loopback; production keeps the real ones. The iEAF and iFR fakes gain a one-shot `override_reply()` for refused acks, garbled and overlong replies.

### Changed

- **iOptron drivers drop checks no input can reach**: issue #2884. The mount wrapper's serial open no longer repeats the empty-port check `connect()` makes first, and the iEFW move folds its slot-count check into the range check (the connect publishes the count before Connected). Three helpers that returned a local now fill the caller's value. No behaviour changes for any reachable input.
