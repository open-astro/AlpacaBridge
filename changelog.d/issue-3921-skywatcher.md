### Fixed
- **Sky-Watcher: a slew, Park or FindHome that was stopped before it began no longer moves the mount, or leaves the slew before it running** (AlpacaCore, issue #3921). An AbortSlew or Unpark sent in that short time was lost, and an AbortSlew that failed there left an axis moving with `Slewing` false.
