### Fixed (tests)
- **iOptron: the zero search case no longer steps the clock before the status poll waits** (AlpacaCore tests, issue #4151): its reconnect repeats a stop that no check has verified, so three tasks wait on the fake clock. The case waited for two, and on a busy host the status poll was not one of them. The driver then reported "No mount state frame for 30 s".
