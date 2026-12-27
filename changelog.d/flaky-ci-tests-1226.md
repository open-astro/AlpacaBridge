### Fixed

- **Gemini motorized flat panels: a cover or light command that a Disconnect overtakes is not reported as a failed move.** The command found the link closed, and the driver kept that as "cover move failed". A read made at the same moment then answered `DriverException` in place of `NotConnected`. The stress test found this in CI.

### Changed (internal)

- **Tests that failed at random in CI wait for the state they need, not for a short real time** (#4064, #4065): the Sky-Watcher jog stop and getter budget, the WandererAstro rotator lost link and cover mode, the Celestron CGX stop checks (now on the simulated clock), the iOptron UTCDate, the Gemini power hub after a retune, the ToupTek odd sub-frame (a smaller simulated sensor), and the two AlpacaHTTP tests that need a free port.
