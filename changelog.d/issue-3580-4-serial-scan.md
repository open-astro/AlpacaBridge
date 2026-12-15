### Breaking changes
- **Saved QHY serial indices can select a different unit** (AlpacaCore, issue #3580). Multiple matching by-id links to one CFW3 or Q-Focuser now count once. Matching raw USB nodes precede raw ACM nodes. **After upgrading:** Check saved auto-detect indices before operating multiple units of one model.

### Changed
- **QHY checks all numbered ttyUSB and ttyACM ports** (AlpacaCore, issue #3580). A CFW3 scan can reset other devices that match the Silicon Labs or CP210x filters, including ttyACM devices. Use an explicit port to avoid probing them.
