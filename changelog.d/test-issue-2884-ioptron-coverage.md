### Added (tests)

- **iOptron driver and discovery failure coverage**: the iEFW filter wheel, the iEAF/iAFS and iFR focusers, the iFR rotator, the iGuider camera, the mount's serial and network auto-detect and its protocol wrapper, issue #2884. The four serial auto-detect scans (`enumerate_iefw_ports`, `enumerate_ieaf_ports`, `enumerate_ifr_ports`, `enumerate_ioptron_ports`) take the by-id, raw node and sysfs directories they read (`catalog::AttachedDeviceRoots`, defaulting to the real ones), as do the by-index resolvers and the iEFW by-index factory, so a case scans a fake tree whose nodes link to the pty fakes. The mount's network sweep reads its known addresses, probe ports, interfaces and routing table through `iOptronScanHooks`, so a case runs it over loopback; production keeps the real ones. The iEAF and iFR fakes gain a one-shot `override_reply()` for refused acks, garbled and overlong replies.

- Cover repeated iGuider stream errors through recovery, iFR cable loss during a status or acknowledgement read, and the mount’s custom tracking-rate multiplier and CommandString replies.

### Fixed

- Preserve the original iFR serial error when a cable pull also prevents restoring Reverse after a failed Sync.

- Reject iOptron guide-rate replies with trailing garbage in either numeric field or extra bytes after both axes.

### Changed

- **iOptron drivers drop checks no input can reach**: issue #2884. The mount wrapper's serial open no longer repeats the empty-port check `connect()` makes first, and the iEFW move folds its slot-count check into the range check (the connect publishes the count before Connected). Three helpers that returned a local now fill the caller's value. No behaviour changes for any reachable input.
