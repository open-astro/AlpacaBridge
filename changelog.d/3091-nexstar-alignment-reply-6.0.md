### Fixed
- **Keep the first Sync bounded when the hand controller garbles its alignment reply** (Celestron telescope, issue #3091): a `J` reply other than chr(0)/chr(1) or ASCII `0`/`1` (for example `?#`) is now a failed alignment query, not "unaligned", so the first SyncToCoordinates keeps the 5 degree bound and a far Sync no longer writes the mount's position or opens the slew gate.
