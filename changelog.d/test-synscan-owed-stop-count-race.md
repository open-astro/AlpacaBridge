### Fixed (tests)

- **Tests: a SynScan test no longer fails at random on a busy CI runner.** The case "SynScan AbortSlew - the next Connect sends a stop that was not verified (#4029)" counted the handset commands while one was still on its way to the fake handset, so a count was sometimes one too high. The fake handset now waits until it has every command the driver sent before a test reads its log. Test code only. (#4196)
