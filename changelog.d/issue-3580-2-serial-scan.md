### Breaking changes
- **Saved Gemini serial indices can select a different unit** (AlpacaCore, issue #3580). Multiple matching by-id links to one focuser, panel or hub now count as one entry. A raw flat panel on ttyUSB10 or higher also comes before raw ttyACM panels. **After upgrading:** Check saved indices if you use multiple units with these connections.

### Changed
- **Gemini finds matching devices on higher ports** (AlpacaCore, issue #3580). The focuser, panel and power hub now scan all numbered ttyUSB and ttyACM ports.
