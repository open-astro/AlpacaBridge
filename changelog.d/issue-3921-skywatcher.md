### Breaking changes
- **Sky-Watcher: a slew to a target below the Minimum altitude limit is refused with `InvalidOperation`** (AlpacaCore, issue #3921), not `InvalidValue`: the coordinates are valid, and the limit in the device settings forbids the slew. A mount with no limit set is not affected. **After upgrading:** if a program or script treats `InvalidValue` as "below the limit", let it handle `InvalidOperation` there. A right ascension or declination outside its range is still `InvalidValue`.

### Fixed
- **Sky-Watcher: a slew, Park or FindHome that was stopped before it began no longer moves the mount, or leaves the slew before it running** (AlpacaCore, issue #3921). An AbortSlew or Unpark sent in that short time was lost, and an AbortSlew that failed there left an axis moving with `Slewing` false.
- **Sky-Watcher: a guide pulse that fails to start no longer restarts tracking** after the client turned it off, or on a faulted link (AlpacaCore, issue #3921). On a faulted link `Tracking` then reads false. A pulse that ends after a link fault starts tracking again only once the mount says that it did not restart.
- **Sky-Watcher: a MoveAxis keeps its 60 s limit until its stop is answered** (AlpacaCore, issue #3921). A stop, an AbortSlew or a new MoveAxis that failed dropped the limit although the axis could still be moving, and a refused new MoveAxis left `Slewing` true, or `Tracking` true with RA at rest.
- **Sky-Watcher: a MoveAxis that loses its axis to a newer command leaves that command alone** (AlpacaCore, issue #3921). A MoveAxis whose wait ran out could stop a new slew's axis, and a late MoveAxis stop could end a newer MoveAxis.
- **Sky-Watcher: an AbortSlew that fails is made good later** (AlpacaCore, issue #3921). The next connect stops an axis it left moving, and the end of a MoveAxis still stops the other axis of the slew it interrupted. An AbortSlew that succeeds settles the earlier one, so a later link loss does not stop a tracking mount.
- **Mounts: the client-silence watchdog tries again after an AbortSlew that failed** (AlpacaCore, issue #3921). It took one axis stop that returned as proof that all motion had ended.

### Added (tests)
- **Sky-Watcher: TrackingRate written during a MoveAxis or a guide pulse on RA**, and the two shared mount scenarios for a failed MoveAxis stop that it skipped (issue #3921). It now also runs the scenarios for a lost GOTO and for a stop without status, and every mount has one for a second MoveAxis whose stop is lost.
