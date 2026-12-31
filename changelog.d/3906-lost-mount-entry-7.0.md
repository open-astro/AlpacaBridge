### Fixed
- **iOptron: a mount entry that lost its link no longer acts on another mount** (AlpacaCore, issue #3906): this needs two iOptron mount entries. When the first one lost its link, the second one could connect. The first entry then read as connected again and polled the second mount. Its Disconnect, or its removal, could stop the axes of the second mount and closed its link, so an AbortSlew no longer reached that mount. The first entry now stays disconnected until its own next Connect, and it sends nothing to the second mount and does not close its link. The stop that it owes its own mount stays on record for that Connect. As in 7.0.0, a Connect of the first entry takes the link from the second one. Tested with simulated mounts, not on hardware.

### Added (tests)
- **Two entries of one mount brand, one with a lost link** (issue #3906): shared cases, run for iOptron, in `lost_mount_entry_cases.h`, and `test_shared_link.cpp`. They also pin the behaviour that stays.
