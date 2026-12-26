### Fixed

- **A flushed serial input no longer ends a healthy link** (AlpacaCore, issue #4094): `util::tty_read()` now polls once more when `read()` returns 0 without `POLLHUP` or `POLLERR`, because a `VMIN=0`/`VTIME=0` port returns 0 when another program flushes the input between `poll()` and `read()`. It reports `EIO` only after a second 0 read.
