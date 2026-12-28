### Changed

- **Rainbow Astro telescopes: a PulseGuide no longer ends the settle time after a slew** (AlpacaCore, issue #3909): a PulseGuide during `SlewSettleTime` moved the mount and made `Slewing` read false at once, so a camera could start before the mount had settled. The settle time now always runs in full, as on the other mounts. The driver refuses a PulseGuide until it ends, with `InvalidOperation`, as ASCOM allows while `Slewing` is true and as Sky-Watcher (direct), Celestron and SynScan mounts do. A program that waits for `Slewing` to read false before it guides needs no change. Not tested on hardware.

### Added (tests)

- **PulseGuide in the settle time on every mount** (issue #3909): a shared mount scenario checks that a PulseGuide, refused or accepted, does not end the settle time. The Rainbow Astro cases check the refusal, the full 300 seconds, and a `SlewToCoordinates` call that waits through it.
