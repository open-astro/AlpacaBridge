### Changed
- **ZWO mount auto-detection uses the shared serial scan** (AlpacaCore, issue #3583). `connectionType: auto` now probes every ZWO USB port at once, by its `/dev/serial/by-id` name or by ZWO's USB vendor ID (`03c3`) on any numbered ttyUSB or ttyACM node, then tries the mount's Wi-Fi access point. Before, it read the raw ports `ttyACM0` to `ttyACM3` only when no by-id name matched. The AM5 tested reports the placeholder USB serial number `123456`; if other units do too, two AM5s share one by-id name, and the second one is now found through its raw port. Serial mounts are still tried before Wi-Fi.

### Added
- **The attached devices list offers a ZWO mount on its USB port** (AlpacaCore, issue #3583). A port with ZWO's USB vendor ID or name can be added as a ZWO telescope from the web UI's attached devices list.
