### Added
- **WiFi API: `Autoconnect` and `JoinFailure`** (AlpacaHTTP, issues #4414 and #4415): `PUT /management/v1/wifi/ap` takes an optional `Autoconnect`, whether the hotspot starts by itself, apart from `Enabled`, whether it runs now. Without it the request works as before. `GET /management/v1/wifi/status` has a `JoinFailure` with the network and the reason when the last join failed. Both are described in `docs/wifi-api.md`.

### Fixed
- **WiFi hotspot: changing its name, password or band while it is off no longer stops it from starting again** (AlpacaHTTP, issue #4414): a device with one WiFi adapter has its hotspot off while it is on your WiFi. A change in the WiFi card then also stored the hotspot as switched off, so it did not start after a restart, even with no saved network in range. Now only the switch changes that. What you will see: the card says "On standby" for a hotspot that starts when no saved network is in range, and says that one you switched off stays off after a restart. A hotspot that an earlier version stored as off stays off: turn it on once in the WiFi card.
- **WiFi: a wrong password can be corrected** (AlpacaHTTP, issue #4415): after a mistyped password, or a new password on your router, every further try used the saved wrong one, and the page did not say why it failed. What you will see: the WiFi card says that the join failed, and why when NetworkManager reports it, also when you come back to the page after the hotspot returned. Tap the network again and it asks for the password; leave it empty to try the saved one.
- **The WiFi page recovers when the system bus restarts** (AlpacaHTTP, issue #3922): every WiFi request failed until the server was restarted. The server now opens a new connection.
- **WiFi: what was tested** (issues #4414 and #4415): these changes were tested only against a simulated NetworkManager, not on a device.

### Added (tests)
- Hotspot edits on standby, `Autoconnect` through the API, failed joins with their reasons, and the WiFi card's messages and password prompt (issues #4414 and #4415). The simulated NetworkManager now sends the device's `StateChanged` signal.
