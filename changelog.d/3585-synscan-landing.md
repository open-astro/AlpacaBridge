### Fixed (tests)
- **SynScan landing test with Tracking off** (AlpacaCore, issue #3585). The fake handset keeps a position error so the second RA move no longer depends on drift. The test checks that the move ends at zero rate without another tracking write.
