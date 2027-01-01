### Changed (docs)

- **Decision record 0006 gives the full time that a Celestron CGX command waits for a guide pulse** (issue #4315): the last read can add its own timeout (500 ms on USB, 1 s on TCP) to the 3.05 s. No behaviour changes.
