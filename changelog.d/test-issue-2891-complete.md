### Added (tests)

- Check the error reported by a SynScan V3 handset when position is unavailable during a GOTO start or landing.
- Verify that Sync updates the right ascension used to correct handset readings at its one-second tick.
- Cover a refused SynScan clock re-sync worker and the retry on the next host-clock event.
- Cover GOTO retries and guiding when a correction cannot start, and AbortSlew taking over from Park, a drifting V3 landing, or a deadline stop.
- Verify which SynScan alt-az Park command reaches the handset when AbortSlew claims the mount during dispatch.
- Exercise a Dec correction and a GOTO completion sample overtaken by a newer command, lost transport during a verified stop, and a pending disconnect after a refused start.
- Hold the connect handshake open while measuring the four snapshot getters and verifying that none issues another handset request.
