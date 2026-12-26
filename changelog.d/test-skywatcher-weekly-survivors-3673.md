### Fixed (tests)

- **Sky-Watcher tests check two timing-dependent supersede and close paths** (AlpacaCore, issue #3673). A test checks that a jog ends a MoveAxis stop body that still polls its axis. Another test checks that the status poll closes a lost link when an exchange held the link at the loss. Before, only a lucky timing window caught a change to either path, so the weekly mutation run reported them as new survivors.
