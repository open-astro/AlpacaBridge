### Fixed
- **Remote Alpaca telescope: an axis a relink stop ended is no jog after the next link loss** (AlpacaCore, issue #4073): the Connect's relink stop now clears `relink_axes_` for every axis the upstream took a stop for, as it goes, and the Connect's store swaps the remaining (all-refused) axes into `axis_moving_`. A later link loss no longer keeps an axis the relink stop already ended, so a following Disconnect or device removal sends no unneeded `MoveAxis(axis, 0)` for it.

### Added (tests)
- **Remote Alpaca telescope link loss: an axis a relink stop ended is no jog after the next refused stops** (issue #4073): a `MoveAxis` lost, then a Connect whose relink stop is taken (and a GoTo lost later, or a stop with no reply failing that Connect), then a Connect whose stops are all refused; the removal sends no `MoveAxis(0, 0)`.
- **Remote Alpaca telescope link loss: an axis its own relink stop ended is no jog after that Connect failed** (issue #4073): AbortSlew refused, `MoveAxis(0, 0)` taken and the next axis's stop with no reply, then a Connect whose stops are all refused; the removal sends no `MoveAxis(0, 0)`.
