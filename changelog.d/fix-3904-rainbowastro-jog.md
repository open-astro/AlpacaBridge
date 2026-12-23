### Changed

- **Rainbow Astro telescopes: a Disconnect stops a running MoveAxis** (AlpacaCore, issue #3904): a client that disconnected during a MoveAxis, a device removed in the web UI and a service shutdown left the axis turning, with no time limit left to stop it. The driver now sends the stop of each moving axis before it closes the link, then puts Tracking and the mount's speed presets back. An accepted GOTO, Park or Find Home still runs on after a Disconnect. If the stop could not be sent, or the mount was not answering, the next Connect stops the mount first. Not tested on hardware.

### Added (tests)

- **Rainbow Astro in the shared mount scenarios and seeded sequences** (issue #3904): the Rainbow Astro driver runs the shared motion scenarios and three fixed seeds, and the nightly job runs fresh seeds. Cases check the order of the stops, Tracking and presets at a Disconnect, and that an unconfirmed stop is owed to the next Connect.
