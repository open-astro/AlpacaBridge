### Fixed (tests)

- **Sky-Watcher AbortSlew resend case no longer counts a third stop on a loaded runner** (issue #2988). In "a stop whose status reads stopped while the axis still moves is sent again (#2966)", Slewing reads false at once, so it did not show that the stop check ended. The case then moved the fake clock 4 s in one jump. The check got one read in its round and sent a correct third stop, and the final count raced that stop. The case now steps the clock until only the status poll waits, so the check has verified and ended. The counts did not change.
