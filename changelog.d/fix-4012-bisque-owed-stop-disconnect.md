### Fixed

- **Bisque: a Disconnect no longer drops a stop the driver still owes** (issue #4012). When the driver had decided to stop a slew, a Park or a FindHome and that stop was not verified yet, a Disconnect forgot it, and the mount could go on moving. The next Connect now sends `Abort()` first and checks it.
- **Bisque: a Disconnect during an AbortSlew keeps the stop** (issue #4012). When the `Abort()` then failed, nothing stopped the slew or the MoveAxis. The next Connect now sends the stop first and checks it.
- **Bisque: a slew that TheSkyX refuses leaves the slew in flight as it was** (issue #4012). The driver compared the landing with the refused target, so `Slewing` raised an error for a good landing, and the 300 s limit started again. The slew in flight now keeps its target, its start and its first limit.
