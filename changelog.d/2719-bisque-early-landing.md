### Fixed

- **A short asynchronous slew reports landed as soon as TheSkyX reports it complete** (Bisque telescope, issue #2719): the status poll and the retarget guard no longer wait for the 8 s Slewing hold before they ask `IsSlewComplete` (decision 0022 rule 3), and every landing clears the hold. A "complete" read while the mount is still at its start position, far from its target, is not a landing until the slew is 8 s old, so a TheSkyX that reports complete before the motion starts does not fail a good slew as a far miss. Fake evidence only.
