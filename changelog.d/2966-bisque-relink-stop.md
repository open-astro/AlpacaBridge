### Fixed
- **Bisque: a lost link during the AbortSlew stop check leaves the Abort to the reconnect** (Bisque telescope, issue #2966): AbortSlew clears Slewing before its stop check verifies the stop. A link lost during that check recorded no relink stop, so the next connect sent no `Abort()` and the mount could go on moving. An unended stop check now counts as motion for the relink record, so the next connect sends `Abort()` (and the MoveAxis stop for an axis the check still owes) first.
- **Bisque: a client disconnect during the AbortSlew stop check also leaves the Abort to the next connect** (Bisque telescope, issue #2966, decision 0009): the disconnect ended the check with no verdict and recorded no stop. It now records the same relink stop as a lost link.

### Changed
- **Bisque: PulseGuide waits for the AbortSlew stop check to end** (Bisque telescope, issue #2966): while the check has not ended, PulseGuide is `InvalidOperation` ("PulseGuide is not allowed until the AbortSlew stop check has verified the stop"). Before, a pulse got through while the check ran, held the socket the check reads on and was cut by a re-sent `Abort()`.
