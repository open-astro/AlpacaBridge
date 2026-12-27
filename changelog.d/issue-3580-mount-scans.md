### Changed
- **Concurrent serial auto-detection for Celestron NexStar, SynScan and OnStep** (AlpacaCore, issue #3580). The three drivers probe each matching port once. NexStar and SynScan now check all numbered ttyUSB and ttyACM nodes. OnStep checks raw nodes in numeric order. For saved entries, see Breaking changes.

### Breaking changes
- **A saved mount index can select a different device** (AlpacaCore, issue #3580). Duplicate by-id names for one port no longer occupy extra positions. Previously omitted ports and the change in raw port order can also move a Celestron NexStar, SynScan or OnStep device. **After upgrading, verify the selected mount before you command motion.** Correct the mount index or set an explicit serial path. Use the same controller for each OnStep accessory.
