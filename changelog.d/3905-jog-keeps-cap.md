### Fixed
- **Mounts: a MoveAxis keeps its 60 s limit until its stop is confirmed** (AlpacaCore, issue #3905). Some commands dropped the limit or the driver's record of the move although the mount could still be moving.
  - **ZWO AM**: a slew over a running MoveAxis now stops the axis before the GOTO, so a refused GOTO leaves nothing running. Sync, SetPark and Unpark leave the limit in place, and a Sync whose own stop ended the move no longer leaves `Slewing` true. A renewal that cannot be sent keeps the limit. Park and FindHome keep the record of the move until its stop is sent.
  - **iOptron**: MoveAxis at rate 0 sends its stop first, so an unanswered status read or a latched link fault no longer holds it back. An AbortSlew that cannot be sent keeps the limit.
  - **Celestron NexStar**: a MoveAxis at rate 0 or an AbortSlew that fails keeps `Slewing` raised and the limit running. A MoveAxis over FindHome no longer leaves `Slewing` true for ever.
  - **Bisque/TheSkyX**: a MoveAxis start that TheSkyX does not confirm is stopped at once, and the limit covers it until that stop is verified. MoveAxis at rate 0 goes out over a faulted link.
  - **SynScan**: a slew over a running MoveAxis stops the axis before the GOTO, and an AbortSlew that fails keeps the limit.

### Changed
- **Bisque/TheSkyX: MoveAxis at rate 0 ends the MoveAxis of both axes** (AlpacaCore, issue #3905). TheSkyX has one stop for both axes, so the other axis always stopped too, but `Slewing` went on reading true until the 60 s limit raised an error. A client that wants the other axis to go on sends its MoveAxis again.

### Added (tests)
- **Ten shared mount scenarios for a MoveAxis whose stop, start or replacement fails** (issue #3905), run over every mount that can have the fault, and cases of their own for Bisque, iOptron, SynScan and ZWO.
