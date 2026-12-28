### Fixed (tests)

- **Three telescope tests no longer fail on a busy CI machine**: the Celestron case for the stop that a home search owes after a Disconnect now releases the held slew only after the driver has cancelled it, so the slew cannot send its GOTO first. The two Sky-Watcher cases that need a failed status read now fail every read of that step, so a read that the driver sends again after a late reply cannot succeed. The Sky-Watcher case for an AbortSlew that is not confirmed also waits for the thread of the stop check before it moves the clock.
