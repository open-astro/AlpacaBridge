### Fixed

- **WandererAstro box, cover and SFW: an auto-detect Connect no longer waits for a second status frame** (AlpacaCore, issue #3482). The auto-detect scan reads a whole frame from the port and closes it, and the Connect reopened the port and waited for the next frame. The WandererBox Pro V3 sends one every 3.2 s, so an auto-detect Connect took 4.6 to 6.9 s on the rig and failed ConformU's 5 s Connect limit on the rig. The Connect now uses the scan's frame when it is at most 3.5 s old once the port is open, and otherwise waits as before. The cover and SFW Connects each lose one frame period of wait (about 1 s and 1.5 s). A fixed serial port is unchanged.

### Added (tests)

- **WandererAstro stream link: the scan's frame seeds an auto-detect Connect, a stale one is dropped, one that ages while the open waits behind another scan's probe is dropped, an SFW frame with no firmware date still waits and, on a silent port, still fails as no status, and an auto-detected SFW on old firmware is still told to update** (issue #3482), for the cover, the SFW filter wheel and the box.
