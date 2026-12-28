### Fixed (tests)
- **Allsky: the coverage gate on `main` no longer depends on a race** (AlpacaCore): one line, the NotConnected answer of a Refresh whose camera is disconnected after its download, was reached only by chance, so a push to `main` failed the full per-file coverage check. A new case reaches it every run.
- **Sky-Watcher: a reconnect test no longer fails on a busy runner** (AlpacaCore): it resumed the paused status poll before the woken poll had parked. The poll then published a fresh frame, the reconnect found a live session and sent no stop.
