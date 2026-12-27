### Breaking changes
- **Saved serial indices can select a different unit** (AlpacaCore, issue #3580). A previously missed PrimaLuceLab USB adapter can precede a raw ACM port, and multiple WandererAstro aliases now count once. **After upgrading:** If you use multiple units of one model, check their assignments and update any affected auto-detect index before operating them.

### Changed
- **PrimaLuceLab and WandererAstro scan all numbered USB and ACM ports** (AlpacaCore, issue #3580). WandererAstro now probes distinct candidates concurrently and reuses a working endpoint on reconnect. For saved entries, see Breaking changes.
