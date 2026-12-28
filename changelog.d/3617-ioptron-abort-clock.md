### Fixed (tests)
- **iOptron AbortSlew tests wait for the stop check** (AlpacaCore, issue #3617). The tests now advance the fake clock only after the verifier is ready, so a busy runner cannot skip the resend.
