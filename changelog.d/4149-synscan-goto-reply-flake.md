### Fixed (tests)
- **SynScan: the case for a stop that was not verified no longer races the reply of the GOTO** (AlpacaCore tests, issue #4149): the case disconnected as soon as the fake handset had the GOTO. On a busy host the Disconnect cut the reply, so the driver did not know that the mount took the GOTO, and the older stop stayed owed. The case now waits until the slew body has the reply.
