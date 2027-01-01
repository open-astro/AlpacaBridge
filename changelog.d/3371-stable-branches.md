### Changed (tests)

- **Rainbow Astro: the branches that only some CI runs took are now covered in every run** (AlpacaCore tests, issue #3371): new cases stop a status poll after each of its exchanges, end a stop check once the motion is no longer its own, and read a poll that is older than a GOTO or runs during a Park's pre-stop. Two test hooks (`status_poll_stopping`, `driver_stop_read_position`) hold the driver at these points; they are empty in production. The branch coverage check stays in report mode.
